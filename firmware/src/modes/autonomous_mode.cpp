#include "autonomous_mode.hpp"
#include "arm_params.hpp"
#include "rover_params.hpp"
#include <algorithm>
#include <cmath>

namespace
{
    constexpr float PI_F                 = 3.14159265358979323846f;
    constexpr float RAD_TO_DEG           = 180.0f / PI_F;
    constexpr float DEG_TO_RAD           = PI_F / 180.0f;

    constexpr float APPROACH_SPEED_MPS   = 0.22f;
    constexpr float ROW_SPEED_MPS        = 0.22f;
    constexpr float CENTER_MAX_SPEED_MPS = 0.12f;
    constexpr float CENTER_KP            = 0.22f;
    constexpr float HEADING_HOLD_KP      = 0.045f;  // rad/s per deg yaw error
    constexpr float HEADING_HOLD_MAX_RPS = 0.90f;

    constexpr float TURN_TARGET_DEG      = 90.0f;
    constexpr float TURN_TOL_DEG         = 2.0f;
    constexpr float TURN_KP_RPS_PER_DEG  = 0.035f;
    constexpr float TURN_MAX_RPS         = 1.25f;
    constexpr float TURN_MIN_RPS         = 0.45f;

    constexpr float CENTER_TOL_NORM      = 0.08f;
    constexpr uint32_t SPOT_SETTLE_MS    = 700;
    constexpr uint32_t CENTER_HOLD_MS    = 180;
    constexpr uint32_t CENTER_TIMEOUT_MS = 2500;
    constexpr uint32_t NONRED_SHOW_MS    = 500;
    constexpr uint32_t PLAT_CENTER_MS    = 2000;

    constexpr float SAFETY_FRONT_US_MM   = 85.0f;
    constexpr float PICK_APPROACH_Z_MM   = 85.0f;
    constexpr float PICK_Z_MM            = 25.0f;
    constexpr float PICK_LIFT_Z_MM       = 145.0f;
    constexpr float PLACE_PRE_Z_MM       = 155.0f;
    constexpr float PLACE_Z_MM           = 128.0f;   // 100 platform + 25 grasp + 3 margin
    constexpr float PLACE_CLEAR_Z_MM     = 175.0f;
    constexpr float PICK_REACH_MIN_MM    = 230.0f;
    constexpr float PICK_REACH_MAX_MM    = 280.0f;

    float wrapRad(float a) { return std::atan2(std::sin(a), std::cos(a)); }
}

const char* autoStateName(AutoState st)
{
    switch (st)
    {
        case AutoState::IDLE:              return "IDLE";
        case AutoState::PREP_ARM:          return "PREP_ARM";
        case AutoState::APPROACH_ROW:      return "APPROACH_ROW";
        case AutoState::TURN_LEFT_90:      return "TURN_LEFT_90";
        case AutoState::SPOT_SETTLE:       return "SPOT_SETTLE";
        case AutoState::SPOT_CENTER:       return "SPOT_CENTER";
        case AutoState::SPOT_SHOW_NONRED:  return "SPOT_SHOW_NONRED";
        case AutoState::DRIVE_NEXT_SPOT:   return "DRIVE_NEXT_SPOT";
        case AutoState::BASE_TO_RIGHT:     return "BASE_TO_RIGHT";
        case AutoState::PICK_PRE_HEIGHT:   return "PICK_PRE_HEIGHT";
        case AutoState::PICK_DESCEND:      return "PICK_DESCEND";
        case AutoState::PICK_GRASP:        return "PICK_GRASP";
        case AutoState::PICK_LIFT:         return "PICK_LIFT";
        case AutoState::HOLD_LIFT_2S:      return "HOLD_LIFT_2S";
        case AutoState::CARRY_POSE:        return "CARRY_POSE";
        case AutoState::DRIVE_TO_PLATFORM: return "DRIVE_TO_PLATFORM";
        case AutoState::PLATFORM_CENTER:   return "PLATFORM_CENTER";
        case AutoState::PLACE_PRE_HEIGHT:  return "PLACE_PRE_HEIGHT";
        case AutoState::PLACE_DESCEND:     return "PLACE_DESCEND";
        case AutoState::PLACE_RELEASE:     return "PLACE_RELEASE";
        case AutoState::PLACE_CLEAR:       return "PLACE_CLEAR";
        case AutoState::HOLD_PLACE_3S:     return "HOLD_PLACE_3S";
        case AutoState::COMPLETE:          return "COMPLETE";
        case AutoState::FAILED:            return "FAILED";
    }
    return "UNKNOWN";
}

AutonomousMode::AutonomousMode(Chassis& chassis, ArmControl& arm, GripperControl& gripper)
    : chassis(chassis), arm(arm), gripper(gripper)
{
}

bool AutonomousMode::isActive() const
{
    return state != AutoState::IDLE && state != AutoState::COMPLETE && state != AutoState::FAILED;
}

const char* AutonomousMode::detectedColorName() const
{
    return (latchedColor == VisionColor::NONE) ? nullptr : visionColorName(latchedColor);
}

void AutonomousMode::enter(AutoState next, uint32_t nowMs)
{
    state = next;
    stateStartMs = nowMs;
    centerHolding = false;
}

float AutonomousMode::yawNowDeg(const AutonomousSensors& s)
{
    if (s.imuValid) return s.yawContinuousDeg;
    const float h = chassis.getHeading();
    odomTurnAccumDeg += wrapRad(h - prevOdomHeadingRad) * RAD_TO_DEG;
    prevOdomHeadingRad = h;
    return odomTurnAccumDeg;
}

void AutonomousMode::beginStraightDrive(float distanceM, float dirSign, const AutonomousSensors& s)
{
    driveStartX = chassis.getX();
    driveStartY = chassis.getY();
    driveTargetM = std::max(0.0f, distanceM);
    driveDirSign = dirSign >= 0.0f ? 1.0f : -1.0f;
    prevOdomHeadingRad = chassis.getHeading();
    refYawDeg = yawNowDeg(s);
}

bool AutonomousMode::driveStraightStep(const AutonomousSensors& s, float speedMps)
{
    const float traveled = std::hypot(chassis.getX() - driveStartX, chassis.getY() - driveStartY);
    if (traveled >= driveTargetM)
    {
        chassis.setVelocity(0.0f, 0.0f);
        return true;
    }

    const float errDeg = refYawDeg - yawNowDeg(s);
    const float w = std::clamp(HEADING_HOLD_KP * errDeg, -HEADING_HOLD_MAX_RPS, HEADING_HOLD_MAX_RPS);
    const float remaining = driveTargetM - traveled;
    const float vMag = (remaining < 0.08f) ? std::max(0.10f, speedMps * (remaining / 0.08f)) : speedMps;
    chassis.setVelocity(driveDirSign * vMag, w);
    return false;
}

bool AutonomousMode::start(uint32_t nowMs, const AutonomousSensors& sensors)
{
    if (!arm.isInitialized() || !arm.geometryConfirmed())
    {
        enter(AutoState::FAILED, nowMs);
        return false;
    }

    spotIndex = 0;
    latchedColor = VisionColor::NONE;
    latchedCamDistMm = 0.0f;
    pickReachMm = ArmParams::PICK_REACH_MM;
    showModal = false;
    odomTurnAccumDeg = 0.0f;
    prevOdomHeadingRad = chassis.getHeading();
    refYawDeg = yawNowDeg(sensors);

    arm.carry();
    gripper.open();
    chassis.setVelocity(0.0f, 0.0f);
    enter(AutoState::PREP_ARM, nowMs);
    return true;
}

void AutonomousMode::stop()
{
    chassis.stop();
    arm.stop();
    gripper.moveToAngle(gripper.angle());
    showModal = false;
    state = AutoState::IDLE;
}

void AutonomousMode::update(uint32_t nowMs, const AutonomousSensors& s)
{
    if (!isActive()) return;
    const uint32_t elapsed = nowMs - stateStartMs;

    switch (state)
    {
        case AutoState::PREP_ARM:
        {
            if (arm.bootMoveDone() && !arm.isMoving() && !gripper.isMoving())
            {
                const float approachM = std::max(0.0f,
                    (RoverParams::STAGE2_START_TO_ROW_MM +
                     RoverParams::STAGE2_ROVER_FRONT_TO_BASE_MM -
                     RoverParams::STAGE2_TARGET_BASE_DIST_MM) / 1000.0f);
                beginStraightDrive(approachM, +1.0f, s);
                enter(AutoState::APPROACH_ROW, nowMs);
            }
            break;
        }

        case AutoState::APPROACH_ROW:
        {
            if (s.usValid && s.usDistanceMm > 0.0f && s.usDistanceMm <= SAFETY_FRONT_US_MM)
            {
                chassis.setVelocity(0.0f, 0.0f);
                prevOdomHeadingRad = chassis.getHeading();
                turnStartYawDeg = yawNowDeg(s);
                enter(AutoState::TURN_LEFT_90, nowMs);
                break;
            }
            if (driveStraightStep(s, APPROACH_SPEED_MPS))
            {
                prevOdomHeadingRad = chassis.getHeading();
                turnStartYawDeg = yawNowDeg(s);
                enter(AutoState::TURN_LEFT_90, nowMs);
            }
            break;
        }

        case AutoState::TURN_LEFT_90:
        {
            const float turnedDeg = yawNowDeg(s) - turnStartYawDeg;
            const float errDeg = TURN_TARGET_DEG - turnedDeg;
            if (errDeg <= TURN_TOL_DEG)
            {
                chassis.setVelocity(0.0f, 0.0f);
                latchedColor = VisionColor::NONE;
                showModal = false;
                enter(AutoState::SPOT_SETTLE, nowMs);
            }
            else
            {
                const float w = std::clamp(TURN_KP_RPS_PER_DEG * errDeg, TURN_MIN_RPS, TURN_MAX_RPS);
                chassis.setVelocity(0.0f, w);
            }
            break;
        }

        case AutoState::SPOT_SETTLE:
        {
            chassis.setVelocity(0.0f, 0.0f);
            if (s.camValid && s.camColor != VisionColor::NONE)
            {
                latchedColor = s.camColor;
                latchedCamDistMm = s.camDistanceMm;
                showModal = true;
            }
            if (elapsed >= SPOT_SETTLE_MS)
            {
                prevOdomHeadingRad = chassis.getHeading();
                refYawDeg = yawNowDeg(s);
                enter(AutoState::SPOT_CENTER, nowMs);
            }
            break;
        }

        case AutoState::SPOT_CENTER:
        {
            if (s.camValid && s.camColor != VisionColor::NONE)
            {
                latchedColor = s.camColor;
                latchedCamDistMm = s.camDistanceMm;
                showModal = true;

                if (std::fabs(s.camOffsetX) <= CENTER_TOL_NORM)
                {
                    chassis.setVelocity(0.0f, 0.0f);
                    if (!centerHolding) { centerHolding = true; centeredSinceMs = nowMs; }
                }
                else
                {
                    centerHolding = false;
                    // On the right-mounted camera, +offsetX is toward the rear (row travel direction).
                    const float v = std::clamp(RoverParams::STAGE2_ROW_TRAVEL_SIGN * s.camOffsetX * CENTER_KP,
                                               -CENTER_MAX_SPEED_MPS, CENTER_MAX_SPEED_MPS);
                    const float w = std::clamp(HEADING_HOLD_KP * (refYawDeg - yawNowDeg(s)),
                                               -HEADING_HOLD_MAX_RPS, HEADING_HOLD_MAX_RPS);
                    chassis.setVelocity(v, w);
                }
            }
            else
            {
                chassis.setVelocity(0.0f, 0.0f);
            }

            const bool settled = centerHolding && (nowMs - centeredSinceMs >= CENTER_HOLD_MS);
            if (settled || elapsed >= CENTER_TIMEOUT_MS)
            {
                chassis.setVelocity(0.0f, 0.0f);
                if (latchedColor == VisionColor::RED)
                {
                    const float camD = (latchedCamDistMm > 0.0f) ? latchedCamDistMm
                                                                 : (RoverParams::STAGE2_TARGET_BASE_DIST_MM - RoverParams::CAM_TO_BASE_RADIAL_MM);
                    pickReachMm = std::clamp(camD + RoverParams::CAM_TO_BASE_RADIAL_MM,
                                             PICK_REACH_MIN_MM, PICK_REACH_MAX_MM);
                    arm.moveBaseTo(-90.0f);
                    gripper.open();
                    enter(AutoState::BASE_TO_RIGHT, nowMs);
                }
                else if (spotIndex < 2)
                {
                    enter(AutoState::SPOT_SHOW_NONRED, nowMs);
                }
                else
                {
                    enter(AutoState::FAILED, nowMs);
                }
            }
            break;
        }

        case AutoState::SPOT_SHOW_NONRED:
        {
            chassis.setVelocity(0.0f, 0.0f);
            if (elapsed >= NONRED_SHOW_MS)
            {
                showModal = false;
                latchedColor = VisionColor::NONE;
                ++spotIndex;
                beginStraightDrive(RoverParams::STAGE2_SPOT_SPACING_MM / 1000.0f,
                                   RoverParams::STAGE2_ROW_TRAVEL_SIGN, s);
                enter(AutoState::DRIVE_NEXT_SPOT, nowMs);
            }
            break;
        }

        case AutoState::DRIVE_NEXT_SPOT:
        {
            if (driveStraightStep(s, ROW_SPEED_MPS))
            {
                enter(AutoState::SPOT_SETTLE, nowMs);
            }
            break;
        }

        case AutoState::BASE_TO_RIGHT:
        {
            chassis.setVelocity(0.0f, 0.0f);
            if (!arm.isMoving() && !arm.isRotationPending() && !arm.isRotating() && !gripper.isMoving())
            {
                if (arm.moveToReachHeight(pickReachMm, PICK_APPROACH_Z_MM) != ArmStatus::OK)
                {
                    enter(AutoState::FAILED, nowMs);
                    break;
                }
                enter(AutoState::PICK_PRE_HEIGHT, nowMs);
            }
            break;
        }

        case AutoState::PICK_PRE_HEIGHT:
        {
            if (arm.armArrived())
            {
                if (arm.moveVertical(PICK_Z_MM) != ArmStatus::OK)
                {
                    enter(AutoState::FAILED, nowMs);
                    break;
                }
                enter(AutoState::PICK_DESCEND, nowMs);
            }
            break;
        }

        case AutoState::PICK_DESCEND:
        {
            if (arm.armArrived())
            {
                gripper.close();
                enter(AutoState::PICK_GRASP, nowMs);
            }
            break;
        }

        case AutoState::PICK_GRASP:
        {
            if (!gripper.isMoving())
            {
                if (arm.moveVertical(PICK_LIFT_Z_MM) != ArmStatus::OK)
                {
                    enter(AutoState::FAILED, nowMs);
                    break;
                }
                enter(AutoState::PICK_LIFT, nowMs);
            }
            break;
        }

        case AutoState::PICK_LIFT:
        {
            if (arm.armArrived())
            {
                enter(AutoState::HOLD_LIFT_2S, nowMs);
            }
            break;
        }

        case AutoState::HOLD_LIFT_2S:
        {
            if (elapsed >= RoverParams::STAGE2_HOLD_LIFT_MS)
            {
                arm.carry();
                enter(AutoState::CARRY_POSE, nowMs);
            }
            break;
        }

        case AutoState::CARRY_POSE:
        {
            if (arm.armArrived())
            {
                const float distMm = RoverParams::STAGE2_PLATFORM_FROM_SPOT1_MM -
                                     static_cast<float>(spotIndex) * RoverParams::STAGE2_SPOT_SPACING_MM;
                beginStraightDrive(std::max(0.0f, distMm / 1000.0f),
                                   RoverParams::STAGE2_ROW_TRAVEL_SIGN, s);
                enter(AutoState::DRIVE_TO_PLATFORM, nowMs);
            }
            break;
        }

        case AutoState::DRIVE_TO_PLATFORM:
        {
            if (driveStraightStep(s, ROW_SPEED_MPS))
            {
                prevOdomHeadingRad = chassis.getHeading();
                refYawDeg = yawNowDeg(s);
                enter(AutoState::PLATFORM_CENTER, nowMs);
            }
            break;
        }

        case AutoState::PLATFORM_CENTER:
        {
            if (s.camValid && s.camColor == VisionColor::RED && std::fabs(s.camOffsetX) > CENTER_TOL_NORM)
            {
                const float v = std::clamp(RoverParams::STAGE2_ROW_TRAVEL_SIGN * s.camOffsetX * CENTER_KP,
                                           -CENTER_MAX_SPEED_MPS, CENTER_MAX_SPEED_MPS);
                const float w = std::clamp(HEADING_HOLD_KP * (refYawDeg - yawNowDeg(s)),
                                           -HEADING_HOLD_MAX_RPS, HEADING_HOLD_MAX_RPS);
                chassis.setVelocity(v, w);
            }
            else
            {
                chassis.setVelocity(0.0f, 0.0f);
                if (s.camValid && s.camColor == VisionColor::RED)
                {
                    if (!centerHolding) { centerHolding = true; centeredSinceMs = nowMs; }
                }
            }

            const bool settled = centerHolding && (nowMs - centeredSinceMs >= CENTER_HOLD_MS);
            if (settled || elapsed >= PLAT_CENTER_MS)
            {
                chassis.setVelocity(0.0f, 0.0f);
                const float placeReach = arm.config().presets[ArmParams::PLACE_PLATFORM_1].reachMm;
                if (arm.moveToReachHeight(placeReach, PLACE_PRE_Z_MM) != ArmStatus::OK)
                {
                    enter(AutoState::FAILED, nowMs);
                    break;
                }
                enter(AutoState::PLACE_PRE_HEIGHT, nowMs);
            }
            break;
        }

        case AutoState::PLACE_PRE_HEIGHT:
        {
            if (arm.armArrived())
            {
                if (arm.moveVertical(PLACE_Z_MM) != ArmStatus::OK)
                {
                    enter(AutoState::FAILED, nowMs);
                    break;
                }
                enter(AutoState::PLACE_DESCEND, nowMs);
            }
            break;
        }

        case AutoState::PLACE_DESCEND:
        {
            if (arm.armArrived())
            {
                gripper.open();
                enter(AutoState::PLACE_RELEASE, nowMs);
            }
            break;
        }

        case AutoState::PLACE_RELEASE:
        {
            if (!gripper.isMoving())
            {
                if (arm.moveVertical(PLACE_CLEAR_Z_MM) != ArmStatus::OK)
                {
                    enter(AutoState::FAILED, nowMs);
                    break;
                }
                enter(AutoState::PLACE_CLEAR, nowMs);
            }
            break;
        }

        case AutoState::PLACE_CLEAR:
        {
            if (arm.armArrived())
            {
                enter(AutoState::HOLD_PLACE_3S, nowMs);
            }
            break;
        }

        case AutoState::HOLD_PLACE_3S:
        {
            if (elapsed >= RoverParams::STAGE2_HOLD_PLACE_MS)
            {
                showModal = false;
                enter(AutoState::COMPLETE, nowMs);
            }
            break;
        }

        case AutoState::IDLE:
        case AutoState::COMPLETE:
        case AutoState::FAILED:
            break;
    }
}
