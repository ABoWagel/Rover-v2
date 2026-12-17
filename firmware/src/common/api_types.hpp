#pragma once
// Plain data types shared by the web layer and the control layer. No Arduino or control headers in here,
// so the communication layer never has to include a control header (and all of it compiles on a PC for tests).
#include <cmath>
#include <cstdint>

struct GripperStatus
{
    float widthMm;    // current (commanded, smoothed) jaw width
    float targetMm;   // where the gripper is heading
    float minMm;      // slider minimum  (fully closed)
    float maxMm;      // slider maximum  (fully open)
    int   angle;      // current servo angle, for debugging
    bool  moving;
};

// What the phone UI needs to know about the arm. Angles are JOINT angles (not servo angles).
struct ArmTelemetry
{
    bool  valid       = false;   // arm initialised
    bool  geometryOk  = false;   // link lengths confirmed -> reach/height moves and limits are available
    float shoulderDeg = 0, elbowDeg = 0, baseDeg = 0;
    float targetShoulderDeg = 0, targetElbowDeg = 0, targetBaseDeg = 0;
    bool  basePending = false;   // arm is moving to rotatePos before the base may turn
    bool  baseTurning = false;   // base is turning (shoulder/elbow are locked)
    bool  moving      = false;
    float reachMm = 0, heightMm = 0;
    bool  hasLimits   = false;   // only filled when the client asks for them (it costs a numeric search)
    float heightMin = 0, heightMax = 0;   // vertical range at the current reach
    float reachMin  = 0, reachMax  = 0;   // horizontal range at the current height
};

struct ChassisTelemetry
{
    bool  valid = false;
    float headingDeg = 0;
    float targetHeadingDeg = 0;
    bool  rotating = false;
    float maxDutyPercent = 100.0f;
};

struct StatusSnapshot
{
    bool             estop      = false;
    bool             autoMode   = false;
    uint8_t          autoRunKind = 0;        // 0 = Full Autonomous, 1 = Color Scan (Plan B)
    const char*      autoState  = nullptr;
    const char*      blockColor = nullptr;   // "RED", "GREEN", "BLUE", or nullptr
    bool             showColorModal = false;
    uint8_t          autoSpot   = 0;
    const char*      spotColors[3] = { nullptr, nullptr, nullptr };
    float            blockDistanceMm = NAN;
    float            ultrasonicMm    = NAN;
    ChassisTelemetry chassis{};
    bool             hasGripper = false;
    GripperStatus    gripper{};
    bool             hasArm     = false;
    ArmTelemetry     arm{};
};

// Result of one command. http 200 = accepted. 'error' points to a string literal (never freed).
struct ApiResult
{
    int         http        = 200;
    const char* error       = nullptr;
    bool        hasAllowed  = false;     // the command was refused; this is the range that WOULD be accepted
    float       allowedMin  = 0;
    float       allowedMax  = 0;
};
