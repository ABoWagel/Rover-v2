#include "arm_api.hpp"
#include <cmath>

namespace ArmApi
{
    namespace
    {
        constexpr float LIMIT_TOL_DEG = 0.5f;     // slider rounding must not cause refusals at the very end

        ApiResult refuse(int http, const char* error, float lo = 0, float hi = 0, bool allowed = false)
        {
            ApiResult r; r.http = http; r.error = error; r.hasAllowed = allowed; r.allowedMin = lo; r.allowedMax = hi;
            return r;
        }

        // true if deg is inside the joint limits, otherwise fills "refusal"
        bool jointOk(const ArmControl& arm, ArmJoint j, float deg, ApiResult& refusal)
        {
            const auto& lim = arm.config().joints[j == ArmJoint::BASE ? 0 : j == ArmJoint::SHOULDER ? 1 : 2];
            if (!std::isfinite(deg) || deg < lim.minDeg - LIMIT_TOL_DEG || deg > lim.maxDeg + LIMIT_TOL_DEG)
            {
                refusal = refuse(400, "JOINT_LIMIT", lim.minDeg, lim.maxDeg, true);
                return false;
            }
            return true;
        }
    }

    ApiResult fromStatus(ArmStatus st, const AxisRange* allowed)
    {
        int http;
        switch (st)
        {
            case ArmStatus::OK:                      return ApiResult{};
            case ArmStatus::NOT_INITIALIZED:         http = 503; break;
            case ArmStatus::GEOMETRY_NOT_CONFIGURED:
            case ArmStatus::BASE_ROTATING:           http = 409; break;     // valid command, wrong state
            default:                                 http = 400; break;     // the command itself is not doable
        }
        const bool rangeError = st == ArmStatus::HEIGHT_OUT_OF_RANGE || st == ArmStatus::REACH_OUT_OF_RANGE;
        const bool withRange  = rangeError && allowed && allowed->valid;
        return refuse(http, armStatusName(st), withRange ? allowed->minMm : 0, withRange ? allowed->maxMm : 0, withRange);
    }

    ApiResult joint(ArmControl& arm, bool hasSh, float sh, bool hasEl, float el)
    {
        if (!hasSh && !hasEl) return refuse(400, "MISSING_ARGUMENT");
        ApiResult bad;
        if (hasSh && !jointOk(arm, ArmJoint::SHOULDER, sh, bad)) return bad;
        if (hasEl && !jointOk(arm, ArmJoint::ELBOW,    el, bad)) return bad;

        ArmStatus st;
        if (hasSh && hasEl) st = arm.moveShoulderElbowTo(sh, el);           // both arrive together
        else                st = arm.moveJointTo(hasSh ? ArmJoint::SHOULDER : ArmJoint::ELBOW, hasSh ? sh : el);   // the other joint is untouched
        return fromStatus(st);
    }

    ApiResult base(ArmControl& arm, float deg)
    {
        ApiResult bad;
        if (!jointOk(arm, ArmJoint::BASE, deg, bad)) return bad;
        return fromStatus(arm.moveBaseTo(deg));
    }

    ApiResult horizontal(ArmControl& arm, float reachMm)
    {
        if (!std::isfinite(reachMm)) return refuse(400, "INVALID_ARGUMENT");
        AxisRange allowed;
        const ArmStatus st = arm.moveHorizontal(reachMm, &allowed);
        return fromStatus(st, &allowed);
    }

    ApiResult vertical(ArmControl& arm, float heightMm)
    {
        if (!std::isfinite(heightMm)) return refuse(400, "INVALID_ARGUMENT");
        AxisRange allowed;
        const ArmStatus st = arm.moveVertical(heightMm, &allowed);
        return fromStatus(st, &allowed);
    }

    ApiResult preset(ArmControl& arm, int index)
    {
        if (index < 0 || (size_t)index >= arm.presetCount()) return refuse(400, "BAD_INDEX");
        return fromStatus(arm.moveToPreset((size_t)index));
    }

    ArmTelemetry telemetry(const ArmControl& arm, bool withLimits)
    {
        ArmTelemetry t;
        t.valid = arm.isInitialized();
        if (!t.valid) return t;

        t.geometryOk        = arm.geometryConfirmed();
        t.shoulderDeg       = arm.jointAngle (ArmJoint::SHOULDER);
        t.elbowDeg          = arm.jointAngle (ArmJoint::ELBOW);
        t.baseDeg           = arm.jointAngle (ArmJoint::BASE);
        t.targetShoulderDeg = arm.targetAngle(ArmJoint::SHOULDER);
        t.targetElbowDeg    = arm.targetAngle(ArmJoint::ELBOW);
        t.targetBaseDeg     = arm.targetAngle(ArmJoint::BASE);
        t.basePending       = arm.isRotationPending();
        t.baseTurning       = arm.isRotating();
        t.moving            = arm.isMoving() || arm.isCartesianMoving();
        t.reachMm           = arm.reachMm();
        t.heightMm          = arm.heightMm();

        if (withLimits && t.geometryOk)
        {
            const ArmEnvelope e = arm.envelope();
            if (e.status == ArmStatus::OK)
            {
                t.hasLimits = true;
                t.heightMin = e.heightAtThisReach.minMm;  t.heightMax = e.heightAtThisReach.maxMm;
                t.reachMin  = e.reachAtThisHeight.minMm;  t.reachMax  = e.reachAtThisHeight.maxMm;
            }
        }
        return t;
    }
}
