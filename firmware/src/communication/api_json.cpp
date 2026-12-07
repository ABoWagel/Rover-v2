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
    // Chassis telemetry (battery, IMU heading) does not exist yet: bat is null and hdg is omitted.
    o.put("{\"mode\":\"%s\",\"bat\":null,\"rotating\":false", s.estop ? "estop" : "manual");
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
