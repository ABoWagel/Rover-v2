// UNIFIED ROVER WEB BENCH.   Environments in platformio.ini:
//   rover_web_full         : arm + gripper + chassis + sensors + Stage 2 autonomous (full range)
//   rover_web_arm_gripper  : arm + gripper ONLY (no DC motor / chassis signals)
//   rover_web_chassis      : chassis + DC motors + sensors ONLY (no arm / gripper signals)
//   rover_web              : combined with ARM_BENCH_PROFILE (+-30 deg safe arm window)
#if !defined(ROVER_WEB_WITH_ARM) && !defined(ROVER_WEB_WITH_CHASSIS)
#define ROVER_WEB_WITH_ARM
#endif

#include <Arduino.h>
#include <WiFi.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include "pin_definitions.hpp"
#include "rover_params.hpp"
#include "wifi_secrets.hpp"
#include "communication/wifi_server.hpp"
#include "bench_common.hpp"
#ifdef ROVER_WEB_WITH_ARM
#include "arm_params.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/arm_control.hpp"
#include "control/arm_api.hpp"
#include "control/gripper_control.hpp"
#endif
#ifdef ROVER_WEB_WITH_CHASSIS
#include "drivers/dc_motor/dc_motor_driver.hpp"
#include "drivers/imu/imu_driver.hpp"
#include "drivers/ultrasonic/ultrasonic_driver.hpp"
#include "drivers/camera/camera_uart_driver.hpp"
#include "control/motor_control.hpp"
#include "control/chassis_control.hpp"
#endif
#if defined(ROVER_WEB_WITH_ARM) && defined(ROVER_WEB_WITH_CHASSIS)
#include "modes/autonomous_mode.hpp"
#endif

namespace
{
#ifdef ROVER_WEB_WITH_ARM
    // ---- arm ----
    const ArmParams::ArmConfig armCfg = ArmParams::defaultConfig();
    ServoMotorDriver baseServo    (makeArmServoConfig(armCfg.joints[0]));
    ServoMotorDriver shoulderServo(makeArmServoConfig(armCfg.joints[1]));
    ServoMotorDriver elbowServo   (makeArmServoConfig(armCfg.joints[2]));
    ArmControl       arm(baseServo, shoulderServo, elbowServo, armCfg);

    // ---- gripper ----
    ServoConfig makeGripperServoConfig()
    {
        ServoConfig c;
        c.pin         = Pins::PIN_GRIPPER_SERVO;
        c.minPulseUs  = RoverParams::GRIPPER_MIN_PULSE_US;
        c.maxPulseUs  = RoverParams::GRIPPER_MAX_PULSE_US;
        c.minAngleDeg = RoverParams::GRIPPER_SERVO_MIN_DEG;
        c.maxAngleDeg = RoverParams::GRIPPER_SERVO_MAX_DEG;
        return c;
    }
    ServoMotorDriver gripperServo(makeGripperServoConfig());
    GripperControl   gripper(gripperServo,
                             RoverParams::GRIPPER_OPEN_ANGLE,   RoverParams::GRIPPER_OPEN_WIDTH_MM,
                             RoverParams::GRIPPER_CLOSED_ANGLE, RoverParams::GRIPPER_CLOSED_WIDTH_MM,
                             RoverParams::GRIPPER_STEP_DELAY_MS);

    constexpr float MIN_WIDTH_MM = std::min(RoverParams::GRIPPER_OPEN_WIDTH_MM, RoverParams::GRIPPER_CLOSED_WIDTH_MM);
    constexpr float MAX_WIDTH_MM = std::max(RoverParams::GRIPPER_OPEN_WIDTH_MM, RoverParams::GRIPPER_CLOSED_WIDTH_MM);
#endif

    WifiServer web;
    bool       webReady = false;

#ifdef ROVER_WEB_WITH_ARM
    enum class ServoBusOwner : uint8_t { IDLE = 0, ARM, GRIPPER };
    ServoBusOwner servoOwner     = ServoBusOwner::IDLE;
    uint32_t      servoGapUntil  = 0;
    uint32_t      lastArmPrintMs = 0;

    void stepArmAndGripperPhased(uint32_t now)
    {
        const bool armBusy  = !arm.bootMoveDone() || arm.isMoving() || arm.isRotationPending() || arm.isRotating();
        const bool gripBusy = gripper.isMoving();

        if (servoOwner == ServoBusOwner::ARM)
        {
            arm.update(now);
            const bool stillBusy = !arm.bootMoveDone() || arm.isMoving() || arm.isRotationPending() || arm.isRotating();
            if (!stillBusy)
            {
                servoOwner    = ServoBusOwner::IDLE;
                servoGapUntil = now + ArmParams::PHASE_GAP_MS;
            }
            return;
        }

        if (servoOwner == ServoBusOwner::GRIPPER)
        {
            arm.syncClock(now);
            gripper.update(now);
            if (!gripper.isMoving())
            {
                servoOwner    = ServoBusOwner::IDLE;
                servoGapUntil = now + ArmParams::PHASE_GAP_MS;
            }
            return;
        }

        // IDLE: keep arm clock synced, let idle open gripper PWM shut off, and wait out settle gap
        arm.syncClock(now);
        if (!gripBusy) gripper.update(now);
        if (static_cast<int32_t>(now - servoGapUntil) < 0) return;

        if (armBusy)
        {
            servoOwner = ServoBusOwner::ARM;
            arm.update(now);
        }
        else if (gripBusy)
        {
            servoOwner = ServoBusOwner::GRIPPER;
            gripper.update(now);
        }
    }

    void logArmTelemetry(uint32_t now)
    {
        const uint32_t periodMs = (arm.isMoving() || gripper.isMoving()) ? 400 : 2500;
        if (now - lastArmPrintMs < periodMs) return;
        lastArmPrintMs = now;
        Serial.printf("[ARM] joint(b=%.1f, s=%.1f, e=%.1f) | servo(b=%.1f, s=%.1f, e=%.1f, g=%.1f) | us(%u,%u,%u,%u) | reach=%.1f height=%.1f\n",
                      arm.jointAngle(ArmJoint::BASE), arm.jointAngle(ArmJoint::SHOULDER), arm.jointAngle(ArmJoint::ELBOW),
                      baseServo.getAngle(), shoulderServo.getAngle(), elbowServo.getAngle(), gripperServo.getAngle(),
                      (unsigned)baseServo.getPulseUs(), (unsigned)shoulderServo.getPulseUs(),
                      (unsigned)elbowServo.getPulseUs(), (unsigned)gripperServo.getPulseUs(),
                      arm.reachMm(), arm.heightMm());
    }
#endif

#ifdef ROVER_WEB_WITH_CHASSIS
    constexpr float PI_F = 3.14159265358979323846f;
    constexpr float kDegToRad = PI_F / 180.0f;
    constexpr float kRadToDeg = 180.0f / PI_F;

    MotorDriver leftDriver(Pins::LEFT_SIDE.pwm, Pins::LEFT_SIDE.dirA, Pins::LEFT_SIDE.dirB,
                           Pins::LEFT_SIDE.encA, Pins::LEFT_SIDE.encB);
    MotorDriver rightDriver(Pins::RIGHT_SIDE.pwm, Pins::RIGHT_SIDE.dirA, Pins::RIGHT_SIDE.dirB,
                            Pins::RIGHT_SIDE.encA, Pins::RIGHT_SIDE.encB);
    MotorController leftWheel(leftDriver, RoverParams::ENCODER_TICKS_PER_WHEEL_REV, RoverParams::WHEEL_RADIUS_M);
    MotorController rightWheel(rightDriver, RoverParams::ENCODER_TICKS_PER_WHEEL_REV, RoverParams::WHEEL_RADIUS_M);
    Chassis chassis(leftWheel, rightWheel, RoverParams::WHEEL_RADIUS_M,
                    RoverParams::TRACK_WIDTH_M, RoverParams::MAX_WHEEL_RAD_PER_SEC);
    ImuDriver        imu;
    UltrasonicDriver ultrasonic(Pins::PIN_US_TRIG, Pins::PIN_US_ECHO);
    CameraUartDriver cameraUart(Serial2, Pins::PIN_CAM_UART_RX, Pins::CAM_UART_BAUD, RoverParams::VISION_DIST_SCALE_MM);
#ifdef ROVER_WEB_WITH_ARM
    AutonomousMode   autoMode(chassis, arm, gripper);
    AutoState        lastLoggedAutoState = AutoState::IDLE;
#endif

    constexpr float MANUAL_LINEAR_ACCEL_MPS_S  = 1.2f;
    constexpr float MANUAL_ANGULAR_ACCEL_RPS_S = 6.0f;

    bool     imuReady = false;
    bool     chassisReady = false;
    bool     headingActive = false;
    bool     manualDriveActive = false;
    float    headingCurrentRad = 0.0f;
    float    targetHeadingRad = 0.0f;
    float    targetHeadingDeg = 0.0f;
    float    headingMaxRateRadPerSec = 0.0f;
    float    headingTurnRateRadPerSec = 0.0f;
    float    headingRemainingRad = 0.0f;
    float    targetManualV = 0.0f;
    float    targetManualW = 0.0f;
    float    rampedV = 0.0f;
    float    rampedW = 0.0f;
    uint32_t headingDurationMs = 0;
    uint32_t headingStartMs = 0;
    uint32_t lastManualCmdMs = 0;
    uint32_t lastChassisUpdateMs = 0;

    float stepToward(float cur, float tgt, float maxStep)
    {
        if (tgt > cur + maxStep) return cur + maxStep;
        if (tgt < cur - maxStep) return cur - maxStep;
        return tgt;
    }

    void resetManualRamp()
    {
        manualDriveActive = false;
        targetManualV = 0.0f;
        targetManualW = 0.0f;
        rampedV = 0.0f;
        rampedW = 0.0f;
    }

    inline bool isAutoActive()
    {
#ifdef ROVER_WEB_WITH_ARM
        return autoMode.isActive();
#else
        return false;
#endif
    }

    bool validMotorPinMap(const Pins::MotorPins& p)
    {
        if (p.pwm >= 34 || p.dirA >= 34 || p.encA >= 40 || p.encB >= 40 ||
            p.pwm == p.dirA || p.pwm == p.encA || p.pwm == p.encB ||
            p.dirA == p.encA || p.dirA == p.encB || p.encA == p.encB)
            return false;
        if (p.dirB != 255 &&
            (p.dirB >= 34 || p.dirB == p.pwm || p.dirB == p.dirA ||
             p.dirB == p.encA || p.dirB == p.encB))
            return false;
        return true;
    }

    bool sidePinMapsDistinct()
    {
        const uint8_t left[] = {Pins::LEFT_SIDE.pwm, Pins::LEFT_SIDE.dirA, Pins::LEFT_SIDE.dirB,
                                Pins::LEFT_SIDE.encA, Pins::LEFT_SIDE.encB};
        const uint8_t right[] = {Pins::RIGHT_SIDE.pwm, Pins::RIGHT_SIDE.dirA, Pins::RIGHT_SIDE.dirB,
                                 Pins::RIGHT_SIDE.encA, Pins::RIGHT_SIDE.encB};
        for (uint8_t l : left)
            for (uint8_t r : right)
                if (l != 255 && l == r) return false;
        return true;
    }

    bool chassisConfigValid()
    {
        return Pins::CHASSIS_PINS_CONFIGURED &&
               validMotorPinMap(Pins::LEFT_SIDE) && validMotorPinMap(Pins::RIGHT_SIDE) &&
               sidePinMapsDistinct() &&
               std::isfinite(RoverParams::ENCODER_TICKS_PER_WHEEL_REV) &&
               RoverParams::ENCODER_TICKS_PER_WHEEL_REV > 0.0f &&
               std::isfinite(RoverParams::WHEEL_RADIUS_M) && RoverParams::WHEEL_RADIUS_M > 0.0f &&
               std::isfinite(RoverParams::TRACK_WIDTH_M) && RoverParams::TRACK_WIDTH_M > 0.0f &&
               std::isfinite(RoverParams::MAX_WHEEL_RAD_PER_SEC) &&
               RoverParams::MAX_WHEEL_RAD_PER_SEC > 0.0f &&
               std::isfinite(RoverParams::DEFAULT_KP) && RoverParams::DEFAULT_KP > 0.0f &&
               std::isfinite(RoverParams::DEFAULT_KI) && RoverParams::DEFAULT_KI >= 0.0f &&
               std::isfinite(RoverParams::DEFAULT_KD) && RoverParams::DEFAULT_KD >= 0.0f &&
               std::isfinite(RoverParams::MAX_INTEGRAL) && RoverParams::MAX_INTEGRAL >= 0.0f &&
               std::isfinite(RoverParams::CHASSIS_HEADING_KP) && RoverParams::CHASSIS_HEADING_KP > 0.0f &&
               std::isfinite(RoverParams::CHASSIS_HEADING_TOLERANCE_DEG) &&
               RoverParams::CHASSIS_HEADING_TOLERANCE_DEG > 0.0f &&
               RoverParams::CHASSIS_HEADING_TOLERANCE_DEG < 90.0f;
    }

    float wrapRadians(float angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    float wrapDegrees(float angle)
    {
        angle = std::fmod(angle, 360.0f);
        return angle < 0.0f ? angle + 360.0f : angle;
    }

    ChassisTelemetry chassisTelemetry()
    {
        if (!chassisReady) return {};
        const float yawRad = imuReady ? (imu.data().yawDeg * kDegToRad) : headingCurrentRad;
        const float headingDeg = wrapDegrees(-yawRad * kRadToDeg);
        return {true, headingDeg, headingActive ? targetHeadingDeg : headingDeg, headingActive, chassis.getMaxDutyCycle()};
    }

    ApiResult chassisSetDuty(float maxDutyPercent)
    {
        if (!chassisReady) return ApiResult{503, "CHASSIS_NOT_AVAILABLE"};
        if (!std::isfinite(maxDutyPercent) || maxDutyPercent < 0.0f || maxDutyPercent > 100.0f)
            return ApiResult{400, "INVALID_ARGUMENT", true, 0.0f, 100.0f};
        chassis.setMaxDutyCycle(maxDutyPercent);
        return ApiResult{};
    }

    ApiResult chassisStop()
    {
        if (!chassisReady) return ApiResult{503, "CHASSIS_NOT_AVAILABLE"};
        headingActive = false;
        headingTurnRateRadPerSec = 0.0f;
        headingRemainingRad = 0.0f;
        resetManualRamp();
        chassis.stop();
        return ApiResult{};
    }

    ApiResult chassisDrive(float linearMps, float angularRadPerSec)
    {
        if (!chassisReady) return ApiResult{503, "CHASSIS_NOT_AVAILABLE"};
        if (isAutoActive()) return ApiResult{409, "AUTO_ACTIVE"};
        if (!std::isfinite(linearMps) || !std::isfinite(angularRadPerSec))
            return ApiResult{400, "INVALID_VELOCITY"};

        const float maxLinear = RoverParams::MAX_WHEEL_RAD_PER_SEC * RoverParams::WHEEL_RADIUS_M;
        const float maxAngular = 2.0f * maxLinear / RoverParams::TRACK_WIDTH_M;
        headingActive = false;
        headingTurnRateRadPerSec = 0.0f;
        headingRemainingRad = 0.0f;
        if (linearMps == 0.0f && angularRadPerSec == 0.0f)
        {
            resetManualRamp();
            chassis.stop();
            return ApiResult{};
        }
        targetManualV = std::clamp(linearMps, -maxLinear, maxLinear);
        targetManualW = std::clamp(angularRadPerSec, -maxAngular, maxAngular);
        manualDriveActive = true;
        lastManualCmdMs = millis();
        // Send immediate gentle first step; updateChassis() ramps smoothly every 10 ms to avoid inrush spikes.
        rampedV = stepToward(rampedV, targetManualV, MANUAL_LINEAR_ACCEL_MPS_S * 0.02f);
        rampedW = stepToward(rampedW, targetManualW, MANUAL_ANGULAR_ACCEL_RPS_S * 0.02f);
        chassis.setVelocity(rampedV, rampedW);
        return ApiResult{};
    }

    ApiResult chassisRotate(float headingDeg, float maxRateDegPerSec)
    {
        if (!chassisReady) return ApiResult{503, "CHASSIS_NOT_AVAILABLE"};
        if (isAutoActive()) return ApiResult{409, "AUTO_ACTIVE"};
        if (!std::isfinite(maxRateDegPerSec) || maxRateDegPerSec <= 0.0f)
            return ApiResult{400, "INVALID_ROTATION_RATE"};

        const float physicalMaxRate = 2.0f * RoverParams::MAX_WHEEL_RAD_PER_SEC *
                                      RoverParams::WHEEL_RADIUS_M / RoverParams::TRACK_WIDTH_M;
        headingMaxRateRadPerSec = std::min(maxRateDegPerSec * kDegToRad, physicalMaxRate);
        if (!std::isfinite(headingMaxRateRadPerSec) || headingMaxRateRadPerSec <= 0.0f)
            return ApiResult{400, "INVALID_ROTATION_RATE"};

        targetHeadingDeg = wrapDegrees(headingDeg);
        targetHeadingRad = -targetHeadingDeg * kDegToRad;
        if (imuReady) headingCurrentRad = imu.data().yawDeg * kDegToRad;
        const float deltaRad = wrapRadians(targetHeadingRad - headingCurrentRad);
        const float tolerance = RoverParams::CHASSIS_HEADING_TOLERANCE_DEG * kDegToRad;
        resetManualRamp();
        if (std::fabs(deltaRad) <= tolerance)
        {
            headingActive = false;
            headingRemainingRad = 0.0f;
            headingCurrentRad = targetHeadingRad;
            chassis.stop();
            return ApiResult{};
        }

        // Turn with a single fixed Left/Right rate and smooth ramp (never flipping direction mid-turn).
        headingTurnRateRadPerSec = (deltaRad >= 0.0f) ? headingMaxRateRadPerSec : -headingMaxRateRadPerSec;
        headingRemainingRad = std::fabs(deltaRad);
        headingDurationMs = static_cast<uint32_t>(std::lround((headingRemainingRad / headingMaxRateRadPerSec) * 1000.0f));
        headingStartMs = millis();
        headingActive = true;
        rampedW = stepToward(0.0f, headingTurnRateRadPerSec, MANUAL_ANGULAR_ACCEL_RPS_S * 0.02f);
        chassis.setVelocity(0.0f, rampedW);
        return ApiResult{};
    }

#ifdef ROVER_WEB_WITH_ARM
    AutonomousSensors readSensors(uint32_t now)
    {
        AutonomousSensors s;
        s.imuValid         = imuReady && imu.status().healthy;
        s.yawContinuousDeg = imu.data().yawContinuousDeg;

        const bool freshCam = cameraUart.isFresh(now);
        const VisionReading& vr = cameraUart.latest();
        s.camValid      = freshCam && vr.detected;
        s.camColor      = static_cast<VisionColor>(vr.color);
        s.camOffsetX    = vr.offsetX;
        s.camDistanceMm = vr.distanceMm;

        s.usValid      = ultrasonic.hasReading(now);
        s.usDistanceMm = ultrasonic.distanceMm();
        return s;
    }

    ApiResult startAutonomous(AutoRunMode runKind)
    {
        if (!chassisReady) return ApiResult{503, "CHASSIS_NOT_AVAILABLE"};
        if (!arm.isInitialized() || !arm.geometryConfirmed())
            return ApiResult{409, "GEOMETRY_NOT_CONFIGURED"};
        if (autoMode.isActive()) return ApiResult{409, "AUTO_ACTIVE"};
        headingActive = false;
        resetManualRamp();
        const AutonomousSensors s = readSensors(millis());
        if (!autoMode.start(millis(), s, runKind))
            return ApiResult{409, "AUTO_START_FAILED"};
        lastLoggedAutoState = AutoState::IDLE;
        Serial.printf("[AUTO] Stage 2 started (%s)\n",
                      runKind == AutoRunMode::COLOR_PLAN_B ? "PLAN_B" : "FULL_AUTO");
        return ApiResult{};
    }
#endif

    void updateChassis(uint32_t now)
    {
        if (imuReady) imu.update();
        ultrasonic.update(now);
        cameraUart.update(now);

        if (!chassisReady || now - lastChassisUpdateMs < 10) return;
        const float dt = static_cast<float>(now - lastChassisUpdateMs) / 1000.0f;
        lastChassisUpdateMs = now;

        if (web.estopLatched())
        {
            headingActive = false;
            resetManualRamp();
#ifdef ROVER_WEB_WITH_ARM
            if (autoMode.isActive()) autoMode.stop();
#endif
            chassis.stop();
        }
#ifdef ROVER_WEB_WITH_ARM
        else if (autoMode.isActive())
        {
            resetManualRamp();
            const AutonomousSensors s = readSensors(now);
            autoMode.update(now, s);
            if (autoMode.currentState() != lastLoggedAutoState)
            {
                lastLoggedAutoState = autoMode.currentState();
                Serial.printf("[AUTO:%s] state=%s spot=%u color=%s spots=[%s,%s,%s] camDist=%.0fmm pickReach=%.0fmm us=%.0fmm\n",
                              autoMode.runMode() == AutoRunMode::COLOR_PLAN_B ? "PLANB" : "FULL",
                              autoMode.stateName(),
                              static_cast<unsigned>(autoMode.currentSpot()),
                              autoMode.detectedColorName() ? autoMode.detectedColorName() : "NONE",
                              autoMode.spotColorName(0) ? autoMode.spotColorName(0) : "--",
                              autoMode.spotColorName(1) ? autoMode.spotColorName(1) : "--",
                              autoMode.spotColorName(2) ? autoMode.spotColorName(2) : "--",
                              autoMode.measuredBlockDistMm(),
                              autoMode.computedPickReachMm(),
                              s.usValid ? s.usDistanceMm : -1.0f);
            }
        }
#endif
        else if (headingActive)
        {
            const uint32_t rotElapsedMs = now - headingStartMs;
            rampedW = stepToward(rampedW, headingTurnRateRadPerSec, MANUAL_ANGULAR_ACCEL_RPS_S * dt);
            if (imuReady)
            {
                headingCurrentRad = imu.data().yawDeg * kDegToRad;
                const float remaining = (headingTurnRateRadPerSec >= 0.0f)
                    ? wrapRadians(targetHeadingRad - headingCurrentRad)
                    : wrapRadians(headingCurrentRad - targetHeadingRad);
                const float tolerance = RoverParams::CHASSIS_HEADING_TOLERANCE_DEG * kDegToRad;
                const uint32_t maxTurnMs = headingDurationMs * 2u + 800u;
                if (remaining <= tolerance || rotElapsedMs >= maxTurnMs)
                {
                    headingActive = false;
                    headingTurnRateRadPerSec = 0.0f;
                    headingRemainingRad = 0.0f;
                    rampedW = 0.0f;
                    chassis.stop();
                }
                else
                {
                    chassis.setVelocity(0.0f, rampedW);
                }
            }
            else
            {
                const float stepRad = std::fabs(rampedW) * dt;
                headingCurrentRad = wrapRadians(headingCurrentRad + rampedW * dt);
                headingRemainingRad = (stepRad < headingRemainingRad) ? (headingRemainingRad - stepRad) : 0.0f;
                const uint32_t maxTurnMs = headingDurationMs + 1200u;
                if (headingRemainingRad <= (RoverParams::CHASSIS_HEADING_TOLERANCE_DEG * kDegToRad) || rotElapsedMs >= maxTurnMs)
                {
                    headingActive = false;
                    headingTurnRateRadPerSec = 0.0f;
                    headingRemainingRad = 0.0f;
                    rampedW = 0.0f;
                    headingCurrentRad = targetHeadingRad;
                    chassis.stop();
                }
                else
                {
                    chassis.setVelocity(0.0f, rampedW);
                }
            }
        }
        else if (manualDriveActive)
        {
            if ((now - lastManualCmdMs) >= 450)
            {
                resetManualRamp();
                chassis.stop();
            }
            else
            {
                rampedV = stepToward(rampedV, targetManualV, MANUAL_LINEAR_ACCEL_MPS_S * dt);
                rampedW = stepToward(rampedW, targetManualW, MANUAL_ANGULAR_ACCEL_RPS_S * dt);
                if (!imuReady && rampedW != 0.0f)
                {
                    headingCurrentRad = wrapRadians(headingCurrentRad + rampedW * dt);
                }
                chassis.setVelocity(rampedV, rampedW);
            }
        }
        chassis.update(dt);
    }
#endif
}

void setup()
{
    Serial.begin(115200);
    // Layer 1: let supply rails and decoupling capacitors charge before any actuator or Wi-Fi spike
    delay(800);
    Serial.println(F("\nRover web controller"));
    Serial.printf("Reset reason : %s\n", Bench::resetReasonName());
    if (esp_reset_reason() == ESP_RST_BROWNOUT)
    {
        Serial.println(F("[POWER] Previous reset was BROWNOUT — extra 1500 ms capacitor settle delay..."));
        delay(1500);
    }

#ifdef ROVER_WEB_WITH_ARM
    // Layer 2: Stagger arm servos one-by-one and finish slow stow BEFORE gripper, chassis, or Wi-Fi
    Serial.println(F("[BOOT] Stage 1/4: Soft-starting arm servos (elbow -> shoulder -> base)..."));
    if (!arm.init())
    {
        if (arm.configError()) Serial.printf("CONFIG ERROR - no pulse sent: %s\n", arm.configError());
        else                   Serial.println(F("ERROR: arm servo driver failed to initialise"));
        return;
    }

#ifdef ARM_BENCH_PROFILE
    Serial.println(F("PROFILE      : BENCH - every joint limited to +-30 servo deg around centre; stow = carry = rotate = boot"));
#else
    Serial.println(F("PROFILE      : FULL (calibrated limits) - only use after the bench calibration"));
#endif
    Serial.printf("Soft start   : assuming boot pose sh %.0f / el %.0f deg, then moving to stow at %.0f deg/s (stagger %u ms)\n",
                  armCfg.bootAngles.shoulderDeg, armCfg.bootAngles.elbowDeg,
                  armCfg.bootSpeedDegPerSec, static_cast<unsigned>(armCfg.bootStaggerMs));
    const uint32_t armWaitStart = millis();
    while (!arm.bootMoveDone() && (millis() - armWaitStart < 15000))
    {
        arm.update(millis());
        delay(10);
    }
    delay(400);

    Serial.println(F("[BOOT] Stage 2/4: Initializing gripper servo..."));
    gripper.init();
    if (!gripperServo.isInitialized()) { Serial.println(F("ERROR: gripper servo failed to initialise")); return; }
    if (RoverParams::GRIPPER_CALIBRATED)
        gripperServo.setAngleLimits((float)Bench::SAFE_MIN_ANGLE, (float)Bench::SAFE_MAX_ANGLE);
    delay(400);

    Serial.printf("Arm pins     : base GPIO%u, shoulder GPIO%u, elbow GPIO%u   gripper GPIO%u\n",
                  armCfg.joints[0].pin, armCfg.joints[1].pin, armCfg.joints[2].pin, Pins::PIN_GRIPPER_SERVO);
    if (!arm.geometryConfirmed())
        Serial.println(F("Arm geometry : NOT CONFIRMED. Angle moves and base rotation work; presets, X/Z moves and limits\n"
                         "               answer 409 GEOMETRY_NOT_CONFIGURED until ArmParams::GEOMETRY_CONFIRMED is true."));
#else
    Serial.println(F("Arm/gripper  : DISABLED in this build (no servo signals generated)"));
#endif

#ifdef ROVER_WEB_WITH_CHASSIS
    // Layer 3: Sequence sensors and motor drivers with pauses (all DC motors stay braked at 0% PWM)
    Serial.println(F("[BOOT] Stage 3/4: Initializing sensors and braked DC motor drivers..."));
    imuReady = imu.init();
    if (imuReady) Serial.println(F("IMU          : MPU6050 ready (yaw tracking enabled)"));
    else          Serial.printf("IMU          : %s (using timed/odometry fallback)\n", imu.lastError());
    delay(150);

    ultrasonic.init();
    cameraUart.init();
    Serial.printf("Sensors      : HC-SR04 (TRIG=%u, ECHO=%u) | CAM UART RX=%u @ %lu\n",
                  Pins::PIN_US_TRIG, Pins::PIN_US_ECHO, Pins::PIN_CAM_UART_RX,
                  static_cast<unsigned long>(Pins::CAM_UART_BAUD));
    delay(150);

    if (chassisConfigValid())
    {
        leftDriver.init();
        delay(150);
        rightDriver.init();
        leftWheel.setPIDGains(RoverParams::DEFAULT_KP, RoverParams::DEFAULT_KI,
                              RoverParams::DEFAULT_KD, RoverParams::MAX_INTEGRAL);
        rightWheel.setPIDGains(RoverParams::DEFAULT_KP, RoverParams::DEFAULT_KI,
                               RoverParams::DEFAULT_KD, RoverParams::MAX_INTEGRAL);
        chassis.setInversion(Pins::INVERT_LEFT_SIDE, Pins::INVERT_RIGHT_SIDE);
        chassis.setMaxDutyCycle(RoverParams::DEFAULT_MAX_DUTY_PERCENT);
        chassis.resetOdometry();
        chassisReady = true;
        lastChassisUpdateMs = millis();
        Serial.println(F("Chassis      : configured; differential drive enabled (10% duty limit, braked at rest)"));
    }
    else
    {
        Serial.println(F("Chassis      : disabled; configure side pins, encoder ticks, wheel speed and PID gains in the headers"));
    }
#else
    Serial.println(F("Chassis      : DISABLED in this build (no DC motor signals generated)"));
#endif

#if defined(ROVER_WEB_WITH_ARM) && defined(ROVER_WEB_WITH_CHASSIS)
    web.onGripperSet([](float mm) { if (!autoMode.isActive()) gripper.moveToWidth(mm); });
    web.onGripperStatus([]() -> GripperStatus {
        return { gripper.width(), gripper.targetWidth(), MIN_WIDTH_MM, MAX_WIDTH_MM, gripper.angle(), gripper.isMoving() };
    });
    web.onArmJoint     ([](bool hs, float sh, bool he, float el) { return autoMode.isActive() ? ApiResult{409, "AUTO_ACTIVE"} : ArmApi::joint(arm, hs, sh, he, el); });
    web.onArmBase      ([](float deg) { return autoMode.isActive() ? ApiResult{409, "AUTO_ACTIVE"} : ArmApi::base(arm, deg); });
    web.onArmHorizontal([](float x)   { return autoMode.isActive() ? ApiResult{409, "AUTO_ACTIVE"} : ArmApi::horizontal(arm, x); });
    web.onArmVertical  ([](float z)   { return autoMode.isActive() ? ApiResult{409, "AUTO_ACTIVE"} : ArmApi::vertical(arm, z); });
    web.onArmPreset    ([](int i)     { return autoMode.isActive() ? ApiResult{409, "AUTO_ACTIVE"} : ArmApi::preset(arm, i); });
    web.onArmStatus    ([](bool lim)  { return ArmApi::telemetry(arm, lim); });
    web.onChassisDrive ([](float v, float w) { return chassisDrive(v, w); });
    web.onChassisStop  ([]() { return chassisStop(); });
    web.onChassisRotate([](float deg, float rate) { return chassisRotate(deg, rate); });
    web.onChassisDuty  ([](float maxDuty) { return chassisSetDuty(maxDuty); });
    web.onChassisStatus([]() { return chassisTelemetry(); });
    web.onAutoStart     ([]() { return startAutonomous(AutoRunMode::FULL_AUTO); });
    web.onAutoPlanBStart([]() { return startAutonomous(AutoRunMode::COLOR_PLAN_B); });
    web.onAutoStatus   ([](StatusSnapshot& s) {
        const uint32_t now = millis();
        const bool camFresh = cameraUart.isFresh(now);
        const VisionReading& vr = cameraUart.latest();
        const bool autoAlive = autoMode.isActive();
        const bool autoDone = autoMode.isComplete() || autoMode.isFailed();
        s.autoMode       = autoAlive;
        s.autoRunKind    = static_cast<uint8_t>(autoMode.runMode());
        s.autoState      = (autoAlive || autoDone) ? autoMode.stateName() : nullptr;
        s.autoSpot       = autoMode.currentSpot();
        for (uint8_t i = 0; i < 3; ++i) s.spotColors[i] = autoMode.spotColorName(i);
        s.blockColor     = (autoAlive && autoMode.detectedColorName())
                               ? autoMode.detectedColorName()
                               : (camFresh && vr.detected ? visionColorName(vr.color) : nullptr);
        s.showColorModal = autoMode.shouldShowColorModal();
        s.blockDistanceMm = autoAlive && autoMode.measuredBlockDistMm() > 0.0f
                              ? autoMode.measuredBlockDistMm()
                              : (camFresh && vr.detected ? vr.distanceMm : NAN);
        s.ultrasonicMm   = ultrasonic.hasReading(now) ? ultrasonic.distanceMm() : NAN;
    });
    web.onEstop([](bool latched) {
        if (!latched) return;
        if (autoMode.isActive()) autoMode.stop();
        arm.stop();
        gripper.moveToAngle(gripper.angle());
        headingActive = false;
        resetManualRamp();
        if (chassisReady) chassis.stop();
    });
#elif defined(ROVER_WEB_WITH_ARM)
    web.onGripperSet([](float mm) { gripper.moveToWidth(mm); });
    web.onGripperStatus([]() -> GripperStatus {
        return { gripper.width(), gripper.targetWidth(), MIN_WIDTH_MM, MAX_WIDTH_MM, gripper.angle(), gripper.isMoving() };
    });
    web.onArmJoint     ([](bool hs, float sh, bool he, float el) { return ArmApi::joint(arm, hs, sh, he, el); });
    web.onArmBase      ([](float deg) { return ArmApi::base(arm, deg); });
    web.onArmHorizontal([](float x)   { return ArmApi::horizontal(arm, x); });
    web.onArmVertical  ([](float z)   { return ArmApi::vertical(arm, z); });
    web.onArmPreset    ([](int i)     { return ArmApi::preset(arm, i); });
    web.onArmStatus    ([](bool lim)  { return ArmApi::telemetry(arm, lim); });
    web.onEstop([](bool latched) {
        if (!latched) return;
        arm.stop();
        gripper.moveToAngle(gripper.angle());
    });
#elif defined(ROVER_WEB_WITH_CHASSIS)
    web.onChassisDrive ([](float v, float w) { return chassisDrive(v, w); });
    web.onChassisStop  ([]() { return chassisStop(); });
    web.onChassisRotate([](float deg, float rate) { return chassisRotate(deg, rate); });
    web.onChassisDuty  ([](float maxDuty) { return chassisSetDuty(maxDuty); });
    web.onChassisStatus([]() { return chassisTelemetry(); });
    web.onAutoStatus   ([](StatusSnapshot& s) {
        const uint32_t now = millis();
        const bool camFresh = cameraUart.isFresh(now);
        const VisionReading& vr = cameraUart.latest();
        s.blockColor      = (camFresh && vr.detected) ? visionColorName(vr.color) : nullptr;
        s.blockDistanceMm = (camFresh && vr.detected) ? vr.distanceMm : NAN;
        s.ultrasonicMm    = ultrasonic.hasReading(now) ? ultrasonic.distanceMm() : NAN;
    });
    web.onEstop([](bool latched) {
        if (!latched) return;
        headingActive = false;
        resetManualRamp();
        if (chassisReady) chassis.stop();
    });
#endif

    // Layer 4: settle before turning on the ~400 mA Wi-Fi SoftAP TX calibration burst
    Serial.println(F("[BOOT] Stage 4/4: Starting Wi-Fi Access Point..."));
    delay(350);
    if (!web.beginAccessPoint(WIFI_AP_SSID, WIFI_AP_PASSWORD))
    {
        Serial.println(F("ERROR: could not start the access point (password must be 8+ characters)"));
        return;
    }
    webReady = true;
    Serial.printf("Join Wi-Fi \"%s\", then open http://%s\n", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop()
{
    if (webReady) web.handleClient();
    const uint32_t now = millis();
#ifdef ROVER_WEB_WITH_ARM
    stepArmAndGripperPhased(now); // strict 1-servo-at-a-time phase arbiter (never overlap arm & gripper under 3 A limit)
    logArmTelemetry(now);
#endif
#ifdef ROVER_WEB_WITH_CHASSIS
    updateChassis(now);
#endif
}
