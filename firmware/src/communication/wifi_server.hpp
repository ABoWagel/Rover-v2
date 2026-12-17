#pragma once
#include <WebServer.h>
#include <functional>
#include <cstdint>
#include "common/api_types.hpp"

// Wi-Fi access point + tiny HTTP server. The control layer is reached only through callbacks that
// main/app code installs, so this file never includes a control or driver header.
//
//   GET  /                          the control page
//   GET  /api/status[?lim=1]        -> {"mode","bat","rotating","grip":{...},"arm":{...}}   (lim=1 adds the arm's live limits)
//   POST /api/gripper/width?mm=N    set the jaw width target        (GET /api/gripper/status also exists)
//   POST /api/arm/joint?sh=A&el=B   shoulder and/or elbow angle (deg)
//   POST /api/arm/base?deg=A        base angle (deg); the arm goes to rotatePos first
//   POST /api/arm/horizontal?x=N    reach in mm, height is kept
//   POST /api/arm/vertical?z=N      height in mm, reach is kept
//   POST /api/arm/preset?i=N        preset index
//   POST /api/chassis/drive?v=MPS&w=RADPS     differential-drive velocity
//   POST /api/chassis/stop                    immediate brake + cancel active heading rotation
//   POST /api/chassis/rotate?deg=D&rate=DEGPS absolute heading target
//   POST /api/chassis/duty?max=PCT            DC motor PWM duty limit [0..100]
//   POST /api/estop , /api/estop/reset      software stop latch. NOT a substitute for the physical e-stop.
//   POST /api/auto/start[?mode=full|planb]  start Stage 2 Full Auto or Plan B Color Scan
//   POST /api/auto/planb                    alias for /api/auto/start?mode=planb
//
// Replies: 200 {"ok":true}, or an error {"error":"NAME"[, "allowed":[min,max]]} with
//   400 = the command itself is not doable / bad argument, 409 = right command, wrong state (e-stop, base turning, geometry),
//   501 = not implemented, 503 = subsystem missing.
class WifiServer
{
    public:
        using GripperSetFn    = std::function<void(float)>;
        using GripperStatusFn = std::function<GripperStatus()>;
        using ArmJointFn      = std::function<ApiResult(bool hasShoulder, float shoulderDeg, bool hasElbow, float elbowDeg)>;
        using ArmValueFn      = std::function<ApiResult(float)>;
        using ArmPresetFn     = std::function<ApiResult(int)>;
        using ArmStatusFn     = std::function<ArmTelemetry(bool withLimits)>;
        using ChassisDriveFn  = std::function<ApiResult(float linearMps, float angularRadPerSec)>;
        using ChassisStopFn   = std::function<ApiResult()>;
        using ChassisRotateFn = std::function<ApiResult(float headingDeg, float maxRateDegPerSec)>;
        using ChassisDutyFn   = std::function<ApiResult(float maxDutyPercent)>;
        using ChassisStatusFn = std::function<ChassisTelemetry()>;
        using AutoStartFn     = std::function<ApiResult()>;
        using AutoPlanBStartFn = std::function<ApiResult()>;
        using AutoStatusFn    = std::function<void(StatusSnapshot&)>;
        using EstopFn         = std::function<void(bool latched)>;

        explicit WifiServer(uint16_t port = 80);

        // Creates the ESP32's own network. Returns false if it could not start
        // (most common cause: password shorter than 8 characters).
        bool beginAccessPoint(const char* ssid, const char* password);

        void handleClient();   // call every loop(), never block in loop()

        void onGripperSet(GripperSetFn fn)       { gripperSet = std::move(fn); }
        void onGripperStatus(GripperStatusFn fn) { gripperStatus = std::move(fn); }
        void onArmJoint(ArmJointFn fn)           { armJoint = std::move(fn); }
        void onArmBase(ArmValueFn fn)            { armBase = std::move(fn); }
        void onArmHorizontal(ArmValueFn fn)      { armHorizontal = std::move(fn); }
        void onArmVertical(ArmValueFn fn)        { armVertical = std::move(fn); }
        void onArmPreset(ArmPresetFn fn)         { armPreset = std::move(fn); }
        void onArmStatus(ArmStatusFn fn)         { armStatus = std::move(fn); }
        void onChassisDrive(ChassisDriveFn fn)  { chassisDrive = std::move(fn); }
        void onChassisStop(ChassisStopFn fn)    { chassisStop = std::move(fn); }
        void onChassisRotate(ChassisRotateFn fn){ chassisRotate = std::move(fn); }
        void onChassisDuty(ChassisDutyFn fn)    { chassisDuty = std::move(fn); }
        void onChassisStatus(ChassisStatusFn fn){ chassisStatus = std::move(fn); }
        void onAutoStart(AutoStartFn fn)        { autoStart = std::move(fn); }
        void onAutoPlanBStart(AutoPlanBStartFn fn) { autoPlanBStart = std::move(fn); }
        void onAutoStatus(AutoStatusFn fn)      { autoStatus = std::move(fn); }
        void onEstop(EstopFn fn)                 { estopFn = std::move(fn); }

        bool estopLatched() const { return estop; }

    private:
        WebServer       server;
        GripperSetFn    gripperSet;
        GripperStatusFn gripperStatus;
        ArmJointFn      armJoint;
        ArmValueFn      armBase, armHorizontal, armVertical;
        ArmPresetFn     armPreset;
        ArmStatusFn     armStatus;
        ChassisDriveFn  chassisDrive;
        ChassisStopFn   chassisStop;
        ChassisRotateFn chassisRotate;
        ChassisDutyFn   chassisDuty;
        ChassisStatusFn chassisStatus;
        AutoStartFn     autoStart;
        AutoPlanBStartFn autoPlanBStart;
        AutoStatusFn    autoStatus;
        EstopFn         estopFn;
        bool            estop = false;     // latched until /api/estop/reset

        void registerRoutes();
        void handleRoot();
        void handleStatus();
        void handleGripperStatus();
        void handleGripperWidth();
        void handleArmJoint();
        void handleArmBase();
        void handleArmHorizontal();
        void handleArmVertical();
        void handleArmPreset();
        void handleChassisDrive();
        void handleChassisStop();
        void handleChassisRotate();
        void handleChassisDuty();
        void handleAutoStart();
        void handleAutoPlanBStart();
        void handleEstop(bool latch);
        void handleNotImplemented();

        void sendGripperJson();
        void sendResult(const ApiResult& r);
        void sendError(int http, const char* name);
        bool motionAllowed();                                        // false (and replies 409) while e-stop is latched
        bool floatArg(const char* name, float& out, bool& present);  // false = invalid, 400 already sent
        bool requiredFloat(const char* name, float& out);            // false = missing/invalid, 400 already sent
};
