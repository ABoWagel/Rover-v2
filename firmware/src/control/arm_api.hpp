#pragma once
// Glue between the HTTP layer and ArmControl: validates a command, calls ArmControl, and turns the
// ArmStatus into an ApiResult (HTTP code + error name + the range that WOULD have been accepted).
// The communication layer only sees ApiResult/ArmTelemetry, never ArmControl.
//
// The robot is the authority on limits: out-of-range values are REFUSED (nothing moves) and the
// allowed range is reported back, they are not silently clamped.
#include "control/arm_control.hpp"
#include "common/api_types.hpp"

namespace ArmApi
{
    ApiResult    joint     (ArmControl& arm, bool hasShoulder, float shoulderDeg, bool hasElbow, float elbowDeg);
    ApiResult    base      (ArmControl& arm, float baseDeg);       // goes through the safe rotatePos sequence
    ApiResult    horizontal(ArmControl& arm, float reachMm);       // keeps the height
    ApiResult    vertical  (ArmControl& arm, float heightMm);      // keeps the reach
    ApiResult    preset    (ArmControl& arm, int index);
    ArmTelemetry telemetry (const ArmControl& arm, bool withLimits);
    ApiResult    fromStatus(ArmStatus st, const AxisRange* allowed = nullptr);
}
