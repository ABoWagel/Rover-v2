#include "api_json.hpp"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>

bool parseFloatStrict(const char* text, float& out)
{
    if (!text || !*text) return false;
    char* end = nullptr;
    const float v = std::strtof(text, &end);
    if (end == text || *end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}

namespace
{
    struct Out
    {
        char*  b;
        size_t cap;
        size_t len = 0;
        bool   ok  = true;

        void put(const char* fmt, ...)
        {
            if (!ok) return;
            va_list ap; va_start(ap, fmt);
            const int n = std::vsnprintf(b + len, cap - len, fmt, ap);
            va_end(ap);
            if (n < 0 || (size_t)n >= cap - len) { ok = false; return; }
            len += (size_t)n;
        }
        void num(float v) { if (std::isfinite(v)) put("%.2f", v); else put("null"); }
    };

    void putArm(Out& o, const ArmTelemetry& a)
    {
        o.put("{\"sh\":");   o.num(a.shoulderDeg);
        o.put(",\"el\":");   o.num(a.elbowDeg);
        o.put(",\"base\":"); o.num(a.baseDeg);
        o.put(",\"tsh\":");  o.num(a.targetShoulderDeg);
        o.put(",\"tel\":");  o.num(a.targetElbowDeg);
        o.put(",\"tbase\":");o.num(a.targetBaseDeg);
        o.put(",\"pend\":%s,\"rot\":%s,\"moving\":%s,\"geom\":%s",
              a.basePending ? "true" : "false", a.baseTurning ? "true" : "false",
              a.moving ? "true" : "false", a.geometryOk ? "true" : "false");
        o.put(",\"reach\":");  o.num(a.reachMm);
        o.put(",\"height\":"); o.num(a.heightMm);
        if (a.hasLimits)
        {
            o.put(",\"lim\":{\"h\":["); o.num(a.heightMin); o.put(","); o.num(a.heightMax);
            o.put("],\"r\":[");         o.num(a.reachMin);  o.put(","); o.num(a.reachMax); o.put("]}");
        }
        o.put("}");
    }
}

int buildStatusJson(char* buf, size_t size, const StatusSnapshot& s)
{
    Out o{buf, size};
    o.put("{\"mode\":\"%s\",\"bat\":null,\"rotating\":%s",
          s.estop ? "estop" : (s.autoMode ? "auto" : "manual"),
          s.chassis.valid && s.chassis.rotating ? "true" : "false");
    if (s.blockColor) o.put(",\"color\":\"%s\"", s.blockColor);
    else              o.put(",\"color\":null");
    o.put(",\"modal\":%s", s.showColorModal ? "true" : "false");
    if (s.autoSpot > 0) o.put(",\"spot\":%u", static_cast<unsigned>(s.autoSpot));
    if (s.autoState)
    {
        o.put(",\"autoKind\":\"%s\"", s.autoRunKind == 1 ? "planb" : "full");
        o.put(",\"autoState\":\"%s\"", s.autoState);
    }
    if (s.autoState || s.spotColors[0] || s.spotColors[1] || s.spotColors[2])
    {
        o.put(",\"spots\":[");
        for (int i = 0; i < 3; ++i)
        {
            if (i > 0) o.put(",");
            if (s.spotColors[i]) o.put("\"%s\"", s.spotColors[i]);
            else                 o.put("null");
        }
        o.put("]");
    }
    if (std::isfinite(s.blockDistanceMm)) { o.put(",\"camDist\":"); o.num(s.blockDistanceMm); }
    if (std::isfinite(s.ultrasonicMm))    { o.put(",\"us\":");      o.num(s.ultrasonicMm); }
    if (s.chassis.valid)
    {
        o.put(",\"hdg\":");  o.num(s.chassis.headingDeg);
        o.put(",\"hdgT\":"); o.num(s.chassis.targetHeadingDeg);
        o.put(",\"duty\":"); o.num(s.chassis.maxDutyPercent);
    }
    if (s.hasGripper)
    {
        o.put(",\"grip\":{\"w\":");  o.num(s.gripper.widthMm);
        o.put(",\"t\":");            o.num(s.gripper.targetMm);
        o.put(",\"min\":");          o.num(s.gripper.minMm);
        o.put(",\"max\":");          o.num(s.gripper.maxMm);
        o.put(",\"moving\":%s}", s.gripper.moving ? "true" : "false");
    }
    if (s.hasArm) { o.put(",\"arm\":"); putArm(o, s.arm); }
    o.put("}");
    return o.ok ? (int)o.len : -1;
}

int buildErrorJson(char* buf, size_t size, const ApiResult& r)
{
    Out o{buf, size};
    o.put("{\"error\":\"%s\"", r.error ? r.error : "ERROR");
    if (r.hasAllowed) { o.put(",\"allowed\":["); o.num(r.allowedMin); o.put(","); o.num(r.allowedMax); o.put("]"); }
    o.put("}");
    return o.ok ? (int)o.len : -1;
}
