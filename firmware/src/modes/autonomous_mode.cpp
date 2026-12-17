#include "autonomous_mode.hpp"
#include "arm_params.hpp"
#include "rover_params.hpp"
#include <algorithm>
#include <cmath>

namespace
{
    constexpr float PI_F                 = 3.14159265358979323846f;
    constexpr float RAD_TO_DEG           = 180.0f / PI_F;

    // Full Autonomous (closed-loop) tuning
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
    constexpr float TURN_NOIMU_RPS       = 1.25f;

    constexpr float CENTER_TOL_NORM      = 0.08f;
    constexpr uint32_t SPOT_SETTLE_MS    = 900;
    constexpr uint32_t CENTER_HOLD_MS    = 180;
    constexpr uint32_t CENTER_TIMEOUT_MS = 2200;
    constexpr uint32_t RED_SHOW_MS       = 1100;
    constexpr uint32_t NONRED_SHOW_MS    = 1300;
    constexpr uint32_t PLAT_CENTER_MS    = 2000;

    // Plan B (bare-minimum variables: color detection ONLY + hardcoded drive/grip/place timings)
    constexpr float    PLANB_DRIVE_MPS     = 0.22f;
    constexpr float    PLANB_ROW_MPS       = 0.22f;
    constexpr float    PLANB_TURN_RPS      = 1.25f;
    constexpr uint32_t PLANB_ARM_WAIT_MS   = 2500;
    constexpr uint32_t PLANB_SCAN_MS       = 1600;
    constexpr uint32_t PLANB_COLOR_HOLD_MS = 1200;
    constexpr uint32_t PLANB_SCAN_MAX_MS   = 2800;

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

    uint32_t msForDistance(float distM, float speedMps)
    {
        if (distM <= 0.0f || speedMps <= 0.0f) return 0;
        return static_cast<uint32_t>(std::lround((distM / speedMps) * 1000.0f));
    }

    uint32_t msForTurnDeg(float deg, float rateRps)
    {
        if (deg <= 0.0f || rateRps <= 0.0f) return 0;
        return static_cast<uint32_t>(std::lround((deg / (rateRps * RAD_TO_DEG)) * 1000.0f));
    }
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
        case AutoState::SPOT_SHOW_RED:     return "SPOT_SHOW_RED";
        case AutoState::SPOT_SHOW_NONRED:  return "SPOT_SHOW_NONRED";
        case AutoState::DRIVE_NEXT_SPOT:   return "DRIVE_NEXT_SPOT";
        case AutoState::PLANB_RETURN_RED:  return "PLANB_RETURN_RED";
        case AutoState::BASE_TO_RIGHT:     return "BASE_TO_RIGHT";
        case AutoState::PICK_PRE_HEIGHT:   return "PICK_PRE_HEIGHT";
        case AutoState::PICK_DESCEND:      return "PICK_DESCEND";
        case AutoState::PICK_GRASP:        return "PICK_GRASP";
        case AutoState::PICK_LIFT:         return "PICK_LIFT";
        case AutoState::HOLD_LIFT_2S:      return "HOLD_LIFT_10S";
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

const char* AutonomousMode::spotColorName(uint8_t idx) const
{
    if (idx >= 3 || spotColors[idx] == VisionColor::NONE) return nullptr;
    return visionColorName(spotColors[idx]);
}

void AutonomousMode::enter(AutoState next, uint32_t nowMs)
{
    state = next;
    stateStartMs = nowMs;
    centerHolding = false;
    subPhase = 0;
    servoSettleUntilMs = 0;
}

void AutonomousMode::resetVotes()
{
    for (uint16_t& v : colorVotes) v = 0;
    firstColorSeen = false;
    firstColorSeenMs = 0;
}

void AutonomousMode::recordColorSample(const AutonomousSensors& s, uint32_t nowMs, bool captureDistance)
{
    if (!s.camValid || s.camColor == VisionColor::NONE) return;
    const uint8_t idx = static_cast<uint8_t>(s.camColor);
    if (idx < 1 || idx > 3) return;

    ++colorVotes[idx];
    if (captureDistance && s.camDistanceMm > 0.0f) latchedCamDistMm = s.camDistanceMm;

    const VisionColor voted = bestVotedColor();
    if (voted != VisionColor::NONE)
    {
        if (!firstColorSeen) { firstColorSeen = true; firstColorSeenMs = nowMs; }
        latchedColor = voted;
        if (spotIndex < 3) spotColors[spotIndex] = voted;
        showModal = true;
    }
}

VisionColor AutonomousMode::bestVotedColor() const
{
    uint8_t bestIdx = 0;
    uint16_t bestCount = 0;
    for (uint8_t i = 1; i <= 3; ++i)
    {
        if (colorVotes[i] > bestCount)
        {
            bestCount = colorVotes[i];
            bestIdx = i;
        }
    }
    return bestCount > 0 ? static_cast<VisionColor>(bestIdx) : VisionColor::NONE;
}

float AutonomousMode::yawNowDeg(const AutonomousSensors& s)
{
    if (s.imuValid) return s.yawContinuousDeg;
    const float h = chassis.getHeading();
    odomTurnAccumDeg += wrapRad(h - prevOdomHeadingRad) * RAD_TO_DEG;
    prevOdomHeadingRad = h;
    return odomTurnAccumDeg;
}

void AutonomousMode::beginStraightDrive(float distanceM, float dirSign, float nominalSpeedMps, const AutonomousSensors& s)
{
    driveStartX = chassis.getX();
    driveStartY = chassis.getY();
    driveTargetM = std::max(0.0f, distanceM);
    driveDirSign = dirSign >= 0.0f ? 1.0f : -1.0f;
    prevOdomHeadingRad = chassis.getHeading();
    refYawDeg = yawNowDeg(s);
    const uint32_t estMs = msForDistance(driveTargetM, nominalSpeedMps);
    driveMaxMs = estMs + estMs / 2u + 800u;
}

void AutonomousMode::beginTimedDrive(uint32_t durationMs, float vMps, float wRps)
{
    driveMaxMs = durationMs;
    timedV = vMps;
    timedW = wRps;
}

bool AutonomousMode::driveStraightStep(const AutonomousSensors& s, float speedMps, uint32_t elapsedMs)
{
    const float traveled = std::hypot(chassis.getX() - driveStartX, chassis.getY() - driveStartY);
    const uint32_t nominalMs = msForDistance(driveTargetM, speedMps);
    // If IMU is absent AND wheel encoders have barely moved past the nominal time, finish on nominal time
    const bool odomStalled = !s.imuValid && (traveled < 0.02f) && (elapsedMs >= nominalMs);
    if (traveled >= driveTargetM || odomStalled || elapsedMs >= driveMaxMs)
    {
        chassis.setVelocity(0.0f, 0.0f);
        return true;
    }

    const float errDeg = s.imuValid ? (refYawDeg - yawNowDeg(s)) : 0.0f;
    const float w = std::clamp(HEADING_HOLD_KP * errDeg, -HEADING_HOLD_MAX_RPS, HEADING_HOLD_MAX_RPS);
    const float remaining = driveTargetM - traveled;
    const float vMag = (!odomStalled && remaining < 0.08f) ? std::max(0.10f, speedMps * (remaining / 0.08f)) : speedMps;
    chassis.setVelocity(driveDirSign * vMag, w);
    return false;
}

bool AutonomousMode::start(uint32_t nowMs, const AutonomousSensors& sensors, AutoRunMode runModeArg)
{
    if (!arm.isInitialized() || !arm.geometryConfirmed())
    {
        enter(AutoState::FAILED, nowMs);
        return false;
    }

    mode = runModeArg;
    spotIndex = 0;
    redSpotIndex = -1;
    for (VisionColor& c : spotColors) c = VisionColor::NONE;
    resetVotes();

    latchedColor = VisionColor::NONE;
    latchedCamDistMm = 0.0f;
    redCamDistMm = 0.0f;
    pickReachMm = ArmParams::PICK_REACH_MM;
    showModal = false;
    odomTurnAccumDeg = 0.0f;
    prevOdomHeadingRad = chassis.getHeading();
    refYawDeg = yawNowDeg(sensors);

    arm.carry();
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
    const bool planB = (mode == AutoRunMode::COLOR_PLAN_B);

    switch (state)
    {
        case AutoState::PREP_ARM:
        {
            if (subPhase == 0)
            {
                const bool armReady = (arm.bootMoveDone() && !arm.isMoving()) ||
                                      (planB && elapsed >= PLANB_ARM_WAIT_MS);
                if (armReady)
                {
                    if (!gripper.isMoving() && gripper.isOpen())
                    {
                        subPhase = 2;
                    }
                    else
                    {
                        servoSettleUntilMs = nowMs + ArmParams::PHASE_GAP_MS;
                        subPhase = 1;
                    }
                }
                break;
            }
            if (subPhase == 1)
            {
                if (static_cast<int32_t>(nowMs - servoSettleUntilMs) >= 0)
                {
                    gripper.open();
                    subPhase = 2;
                }
                break;
            }
            if (!gripper.isMoving())
            {
                const float approachM = std::max(0.0f,
                    (RoverParams::STAGE2_START_TO_ROW_MM +
                     RoverParams::STAGE2_ROVER_FRONT_TO_BASE_MM -
                     RoverParams::STAGE2_TARGET_BASE_DIST_MM) / 1000.0f);
                if (planB)
                    beginTimedDrive(msForDistance(approachM, PLANB_DRIVE_MPS), PLANB_DRIVE_MPS, 0.0f);
                else
                    beginStraightDrive(approachM, +1.0f, APPROACH_SPEED_MPS, s);
                enter(AutoState::APPROACH_ROW, nowMs);
            }
            break;
        }

        case AutoState::APPROACH_ROW:
        {
            if (planB)
            {
                if (elapsed >= driveMaxMs)
                {
                    chassis.setVelocity(0.0f, 0.0f);
                    turnMaxMs = msForTurnDeg(TURN_TARGET_DEG, PLANB_TURN_RPS);
                    enter(AutoState::TURN_LEFT_90, nowMs);
                }
                else
                {
                    chassis.setVelocity(timedV, timedW);
                }
                break;
            }

            if (s.usValid && s.usDistanceMm > 0.0f && s.usDistanceMm <= SAFETY_FRONT_US_MM)
            {
                chassis.setVelocity(0.0f, 0.0f);
                prevOdomHeadingRad = chassis.getHeading();
                turnStartYawDeg = yawNowDeg(s);
                turnMaxMs = msForTurnDeg(TURN_TARGET_DEG, TURN_NOIMU_RPS);
                enter(AutoState::TURN_LEFT_90, nowMs);
                break;
            }
            if (driveStraightStep(s, APPROACH_SPEED_MPS, elapsed))
            {
                prevOdomHeadingRad = chassis.getHeading();
                turnStartYawDeg = yawNowDeg(s);
                turnMaxMs = msForTurnDeg(TURN_TARGET_DEG, TURN_NOIMU_RPS);
                enter(AutoState::TURN_LEFT_90, nowMs);
            }
            break;
        }

        case AutoState::TURN_LEFT_90:
        {
            if (planB)
            {
                if (elapsed >= turnMaxMs)
                {
                    chassis.setVelocity(0.0f, 0.0f);
                    resetVotes();
                    latchedColor = VisionColor::NONE;
                    showModal = false;
                    enter(AutoState::SPOT_SETTLE, nowMs);
                }
                else
                {
                    chassis.setVelocity(0.0f, PLANB_TURN_RPS);
                }
                break;
            }

            if (s.imuValid)
            {
                const float turnedDeg = yawNowDeg(s) - turnStartYawDeg;
                const float errDeg = TURN_TARGET_DEG - turnedDeg;
                if (errDeg <= TURN_TOL_DEG)
                {
                    chassis.setVelocity(0.0f, 0.0f);
                    resetVotes();
                    latchedColor = VisionColor::NONE;
                    showModal = false;
                    enter(AutoState::SPOT_SETTLE, nowMs);
                }
                else
                {
                    const float w = std::clamp(TURN_KP_RPS_PER_DEG * errDeg, TURN_MIN_RPS, TURN_MAX_RPS);
                    chassis.setVelocity(0.0f, w);
                }
            }
            else
            {
                // Without IMU: use wheel odometry if counting, with single-rate timed fallback if encoders do not advance
                const float turnedDeg = std::fabs(yawNowDeg(s) - turnStartYawDeg);
                const bool odomDone = turnedDeg >= (TURN_TARGET_DEG - TURN_TOL_DEG);
                const bool timedDone = (turnedDeg < 3.0f && elapsed >= turnMaxMs) || (elapsed >= turnMaxMs * 2u + 400u);
                if (odomDone || timedDone)
                {
                    chassis.setVelocity(0.0f, 0.0f);
                    resetVotes();
                    latchedColor = VisionColor::NONE;
                    showModal = false;
                    enter(AutoState::SPOT_SETTLE, nowMs);
                }
                else
                {
                    chassis.setVelocity(0.0f, TURN_NOIMU_RPS);
                }
            }
            break;
        }

        case AutoState::SPOT_SETTLE:
        {
            chassis.setVelocity(0.0f, 0.0f);
            recordColorSample(s, nowMs, !planB);

            if (planB)
            {
                const bool minShown = !firstColorSeen || (nowMs - firstColorSeenMs >= PLANB_COLOR_HOLD_MS);
                if ((elapsed >= PLANB_SCAN_MS && minShown) || elapsed >= PLANB_SCAN_MAX_MS)
                {
                    latchedColor = bestVotedColor();
                    if (spotIndex < 3) spotColors[spotIndex] = latchedColor;
                    if (latchedColor == VisionColor::RED && redSpotIndex < 0)
                    {
                        redSpotIndex = static_cast<int8_t>(spotIndex);
                    }

                    if (spotIndex < 2)
                    {
                        showModal = false;
                        ++spotIndex;
                        const float stepM = RoverParams::STAGE2_SPOT_SPACING_MM / 1000.0f;
                        beginTimedDrive(msForDistance(stepM, PLANB_ROW_MPS),
                                        RoverParams::STAGE2_ROW_TRAVEL_SIGN * PLANB_ROW_MPS, 0.0f);
                        enter(AutoState::DRIVE_NEXT_SPOT, nowMs);
                    }
                    else if (redSpotIndex < 0)
                    {
                        showModal = false;
                        enter(AutoState::FAILED, nowMs);
                    }
                    else
                    {
                        spotIndex = static_cast<uint8_t>(redSpotIndex);
                        latchedColor = VisionColor::RED;
                        pickReachMm = ArmParams::PICK_REACH_MM;
                        showModal = false;
                        const uint8_t stepsBack = static_cast<uint8_t>(2 - redSpotIndex);
                        if (stepsBack == 0)
                        {
                            if (arm.moveBaseTo(-90.0f) != ArmStatus::OK)
                            {
                                enter(AutoState::FAILED, nowMs);
                                break;
                            }
                            enter(AutoState::BASE_TO_RIGHT, nowMs);
                        }
                        else
                        {
                            const float backM = (static_cast<float>(stepsBack) * RoverParams::STAGE2_SPOT_SPACING_MM) / 1000.0f;
                            beginTimedDrive(msForDistance(backM, PLANB_ROW_MPS),
                                            -RoverParams::STAGE2_ROW_TRAVEL_SIGN * PLANB_ROW_MPS, 0.0f);
                            enter(AutoState::PLANB_RETURN_RED, nowMs);
                        }
                    }
                }
                break;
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
            recordColorSample(s, nowMs, true);
            if (s.camValid && s.camColor != VisionColor::NONE)
            {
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
                    const float w = s.imuValid
                        ? std::clamp(HEADING_HOLD_KP * (refYawDeg - yawNowDeg(s)), -HEADING_HOLD_MAX_RPS, HEADING_HOLD_MAX_RPS)
                        : 0.0f;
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
                const VisionColor voted = bestVotedColor();
                if (voted != VisionColor::NONE) latchedColor = voted;
                if (spotIndex < 3) spotColors[spotIndex] = latchedColor;

                if (latchedColor == VisionColor::RED)
                {
                    if (redSpotIndex < 0)
                    {
                        redSpotIndex = static_cast<int8_t>(spotIndex);
                        redCamDistMm = latchedCamDistMm;
                    }
                    showModal = true;
                    enter(AutoState::SPOT_SHOW_RED, nowMs);
                }
                else
                {
                    showModal = (latchedColor != VisionColor::NONE);
                    enter(AutoState::SPOT_SHOW_NONRED, nowMs);
                }
            }
            break;
        }

        case AutoState::SPOT_SHOW_RED:
        {
            chassis.setVelocity(0.0f, 0.0f);
            showModal = true;
            if (elapsed >= RED_SHOW_MS)
            {
                advanceOrReturnToRed(nowMs, s);
            }
            break;
        }

        case AutoState::SPOT_SHOW_NONRED:
        {
            chassis.setVelocity(0.0f, 0.0f);
            if (elapsed >= NONRED_SHOW_MS)
            {
                advanceOrReturnToRed(nowMs, s);
            }
            break;
        }

        case AutoState::DRIVE_NEXT_SPOT:
        {
            if (planB)
            {
                if (elapsed >= driveMaxMs)
                {
                    chassis.setVelocity(0.0f, 0.0f);
                    resetVotes();
                    latchedColor = VisionColor::NONE;
                    showModal = false;
                    enter(AutoState::SPOT_SETTLE, nowMs);
                }
                else
                {
                    chassis.setVelocity(timedV, timedW);
                }
                break;
            }

            if (driveStraightStep(s, ROW_SPEED_MPS, elapsed))
            {
                resetVotes();
                latchedColor = VisionColor::NONE;
                showModal = false;
                enter(AutoState::SPOT_SETTLE, nowMs);
            }
            break;
        }

        case AutoState::PLANB_RETURN_RED:
        {
            if (planB)
            {
                if (elapsed >= driveMaxMs)
                {
                    chassis.setVelocity(0.0f, 0.0f);
                    if (arm.moveBaseTo(-90.0f) != ArmStatus::OK)
                    {
                        enter(AutoState::FAILED, nowMs);
                        break;
                    }
                    enter(AutoState::BASE_TO_RIGHT, nowMs);
                }
                else
                {
                    chassis.setVelocity(timedV, timedW);
                }
                break;
            }

            if (driveStraightStep(s, ROW_SPEED_MPS, elapsed))
            {
                if (arm.moveBaseTo(-90.0f) != ArmStatus::OK)
                {
                    enter(AutoState::FAILED, nowMs);
                    break;
                }
                enter(AutoState::BASE_TO_RIGHT, nowMs);
            }
            break;
        }

        case AutoState::BASE_TO_RIGHT:
        {
            chassis.setVelocity(0.0f, 0.0f);
            if (subPhase == 0)
            {
                if (!arm.isMoving() && !arm.isRotationPending() && !arm.isRotating())
                {
                    servoSettleUntilMs = nowMs + ArmParams::PHASE_GAP_MS;
                    subPhase = 1;
                }
                break;
            }
            if (subPhase == 1)
            {
                if (static_cast<int32_t>(nowMs - servoSettleUntilMs) >= 0)
                {
                    gripper.open();
                    subPhase = 2;
                }
                break;
            }
            if (subPhase == 2)
            {
                if (!gripper.isMoving())
                {
                    servoSettleUntilMs = nowMs + ArmParams::PHASE_GAP_MS;
                    subPhase = 3;
                }
                break;
            }
            if (static_cast<int32_t>(nowMs - servoSettleUntilMs) >= 0)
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
            if (subPhase == 0)
            {
                if (arm.armArrived())
                {
                    servoSettleUntilMs = nowMs + ArmParams::PHASE_GAP_MS;
                    subPhase = 1;
                }
                break;
            }
            if (static_cast<int32_t>(nowMs - servoSettleUntilMs) >= 0)
            {
                gripper.close();
                enter(AutoState::PICK_GRASP, nowMs);
            }
            break;
        }

        case AutoState::PICK_GRASP:
        {
            if (subPhase == 0)
            {
                if (!gripper.isMoving())
                {
                    servoSettleUntilMs = nowMs + ArmParams::PHASE_GAP_MS;
                    subPhase = 1;
                }
                break;
            }
            if (static_cast<int32_t>(nowMs - servoSettleUntilMs) >= 0)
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
                showModal = false;
                arm.carry();
                enter(AutoState::CARRY_POSE, nowMs);
            }
            break;
        }

        case AutoState::CARRY_POSE:
        {
            if (arm.armArrived())
            {
                const float distM = std::max(0.0f,
                    (RoverParams::STAGE2_PLATFORM_FROM_SPOT1_MM -
                     static_cast<float>(spotIndex) * RoverParams::STAGE2_SPOT_SPACING_MM) / 1000.0f);
                if (planB)
                {
                    beginTimedDrive(msForDistance(distM, PLANB_ROW_MPS),
                                    RoverParams::STAGE2_ROW_TRAVEL_SIGN * PLANB_ROW_MPS, 0.0f);
                }
                else
                {
                    beginStraightDrive(distM, RoverParams::STAGE2_ROW_TRAVEL_SIGN, ROW_SPEED_MPS, s);
                }
                enter(AutoState::DRIVE_TO_PLATFORM, nowMs);
            }
            break;
        }

        case AutoState::DRIVE_TO_PLATFORM:
        {
            if (planB)
            {
                if (elapsed >= driveMaxMs)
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
                else
                {
                    chassis.setVelocity(timedV, timedW);
                }
                break;
            }

            if (driveStraightStep(s, ROW_SPEED_MPS, elapsed))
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
                const float w = s.imuValid
                    ? std::clamp(HEADING_HOLD_KP * (refYawDeg - yawNowDeg(s)), -HEADING_HOLD_MAX_RPS, HEADING_HOLD_MAX_RPS)
                    : 0.0f;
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
            if (subPhase == 0)
            {
                if (arm.armArrived())
                {
                    servoSettleUntilMs = nowMs + ArmParams::PHASE_GAP_MS;
                    subPhase = 1;
                }
                break;
            }
            if (static_cast<int32_t>(nowMs - servoSettleUntilMs) >= 0)
            {
                gripper.open();
                enter(AutoState::PLACE_RELEASE, nowMs);
            }
            break;
        }

        case AutoState::PLACE_RELEASE:
        {
            if (subPhase == 0)
            {
                if (!gripper.isMoving())
                {
                    servoSettleUntilMs = nowMs + ArmParams::PHASE_GAP_MS;
                    subPhase = 1;
                }
                break;
            }
            if (static_cast<int32_t>(nowMs - servoSettleUntilMs) >= 0)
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

void AutonomousMode::advanceOrReturnToRed(uint32_t nowMs, const AutonomousSensors& s)
{
    showModal = false;
    if (spotIndex < 2)
    {
        latchedColor = VisionColor::NONE;
        ++spotIndex;
        beginStraightDrive(RoverParams::STAGE2_SPOT_SPACING_MM / 1000.0f,
                           RoverParams::STAGE2_ROW_TRAVEL_SIGN, ROW_SPEED_MPS, s);
        enter(AutoState::DRIVE_NEXT_SPOT, nowMs);
        return;
    }

    if (redSpotIndex < 0)
    {
        enter(AutoState::FAILED, nowMs);
        return;
    }

    spotIndex = static_cast<uint8_t>(redSpotIndex);
    latchedColor = VisionColor::RED;
    latchedCamDistMm = redCamDistMm;
    showModal = true;
    const float camD = (redCamDistMm > 0.0f)
        ? redCamDistMm
        : (RoverParams::STAGE2_TARGET_BASE_DIST_MM - RoverParams::CAM_TO_BASE_RADIAL_MM);
    pickReachMm = std::clamp(camD + RoverParams::CAM_TO_BASE_RADIAL_MM,
                             PICK_REACH_MIN_MM, PICK_REACH_MAX_MM);

    const uint8_t stepsBack = static_cast<uint8_t>(2 - redSpotIndex);
    if (stepsBack == 0)
    {
        if (arm.moveBaseTo(-90.0f) != ArmStatus::OK)
        {
            enter(AutoState::FAILED, nowMs);
            return;
        }
        enter(AutoState::BASE_TO_RIGHT, nowMs);
    }
    else
    {
        const float backM = (static_cast<float>(stepsBack) * RoverParams::STAGE2_SPOT_SPACING_MM) / 1000.0f;
        beginStraightDrive(backM, -RoverParams::STAGE2_ROW_TRAVEL_SIGN, ROW_SPEED_MPS, s);
        enter(AutoState::PLANB_RETURN_RED, nowMs);
    }
}
