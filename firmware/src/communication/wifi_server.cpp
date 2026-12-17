#include "wifi_server.hpp"
#include <WiFi.h>
#include <cstdio>
#include <cstring>
#include "api_json.hpp"
#include "web_ui_html.hpp"

WifiServer::WifiServer(uint16_t port) : server(port) {}

bool WifiServer::beginAccessPoint(const char* ssid, const char* password)
{
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(ssid, password)) return false;
    registerRoutes();
    server.begin();
    return true;
}

void WifiServer::registerRoutes()
{
    server.on("/",                      HTTP_GET,  [this]() { handleRoot(); });
    server.on("/api/status",            HTTP_GET,  [this]() { handleStatus(); });
    server.on("/api/gripper/status",    HTTP_GET,  [this]() { handleGripperStatus(); });
    server.on("/api/gripper/width",     HTTP_POST, [this]() { handleGripperWidth(); });
    server.on("/api/arm/joint",         HTTP_POST, [this]() { handleArmJoint(); });
    server.on("/api/arm/base",          HTTP_POST, [this]() { handleArmBase(); });
    server.on("/api/arm/horizontal",    HTTP_POST, [this]() { handleArmHorizontal(); });
    server.on("/api/arm/vertical",      HTTP_POST, [this]() { handleArmVertical(); });
    server.on("/api/arm/preset",        HTTP_POST, [this]() { handleArmPreset(); });
    server.on("/api/estop",             HTTP_POST, [this]() { handleEstop(true); });
    server.on("/api/estop/reset",       HTTP_POST, [this]() { handleEstop(false); });
    server.on("/api/chassis/drive",     HTTP_POST, [this]() { handleChassisDrive(); });
    server.on("/api/chassis/stop",      HTTP_POST, [this]() { handleChassisStop(); });
    server.on("/api/chassis/rotate",    HTTP_POST, [this]() { handleChassisRotate(); });
    server.on("/api/chassis/duty",      HTTP_POST, [this]() { handleChassisDuty(); });
    server.on("/api/auto/start",        HTTP_POST, [this]() { handleAutoStart(); });
    server.on("/api/auto/planb",        HTTP_POST, [this]() { handleAutoPlanBStart(); });
    server.onNotFound([this]() { sendError(404, "NOT_FOUND"); });
}

void WifiServer::handleClient() { server.handleClient(); }

// ---------------------------------------------------------------------------------------------
//  Helpers
// ---------------------------------------------------------------------------------------------
void WifiServer::sendError(int http, const char* name)
{
    ApiResult r; r.http = http; r.error = name;
    sendResult(r);
}

void WifiServer::sendResult(const ApiResult& r)
{
    server.sendHeader("Cache-Control", "no-store");
    if (r.http == 200) { server.send(200, "application/json", "{\"ok\":true}"); return; }

    char buf[160];
    if (buildErrorJson(buf, sizeof(buf), r) < 0) std::snprintf(buf, sizeof(buf), "{\"error\":\"ERROR\"}");
    server.send(r.http, "application/json", buf);
}

bool WifiServer::motionAllowed()
{
    if (!estop) return true;
    sendError(409, "ESTOP_ACTIVE");
    return false;
}

bool WifiServer::floatArg(const char* name, float& out, bool& present)
{
    present = server.hasArg(name);
    if (!present) return true;
    const String text = server.arg(name);
    if (parseFloatStrict(text.c_str(), out)) return true;
    sendError(400, "INVALID_ARGUMENT");
    return false;
}

bool WifiServer::requiredFloat(const char* name, float& out)
{
    bool present = false;
    if (!floatArg(name, out, present)) return false;
    if (!present) { sendError(400, "MISSING_ARGUMENT"); return false; }
    return true;
}

// ---------------------------------------------------------------------------------------------
//  Page and status
// ---------------------------------------------------------------------------------------------
void WifiServer::handleRoot()
{
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", WEB_UI_HTML);
}

void WifiServer::handleStatus()
{
    StatusSnapshot s;
    s.estop = estop;
    if (chassisStatus) s.chassis = chassisStatus();
    if (autoStatus)    autoStatus(s);
    if (gripperStatus) { s.hasGripper = true; s.gripper = gripperStatus(); }
    if (armStatus)
    {
        const bool limits = server.hasArg("lim") && std::strcmp(server.arg("lim").c_str(), "1") == 0;
        s.arm    = armStatus(limits);        // the limit search only runs when the page asks for it
        s.hasArm = s.arm.valid;
    }

    char buf[1024];
    if (buildStatusJson(buf, sizeof(buf), s) < 0) { sendError(500, "STATUS_TOO_LARGE"); return; }
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", buf);
}

// ---------------------------------------------------------------------------------------------
//  Gripper (unchanged behaviour, now also refused while e-stop is latched)
// ---------------------------------------------------------------------------------------------
void WifiServer::handleGripperStatus() { sendGripperJson(); }

void WifiServer::handleGripperWidth()
{
    if (!gripperSet) { sendError(503, "GRIPPER_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;

    float mm = 0;
    if (!requiredFloat("mm", mm)) return;

    gripperSet(mm);          // GripperControl clamps it to [closed, open]
    sendGripperJson();
}

void WifiServer::sendGripperJson()
{
    if (!gripperStatus) { sendError(503, "GRIPPER_NOT_AVAILABLE"); return; }

    const GripperStatus s = gripperStatus();
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "{\"width\":%.1f,\"target\":%.1f,\"min\":%.1f,\"max\":%.1f,\"angle\":%d,\"moving\":%s}",
                  s.widthMm, s.targetMm, s.minMm, s.maxMm, s.angle, s.moving ? "true" : "false");
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", buf);
}

// ---------------------------------------------------------------------------------------------
//  Arm
// ---------------------------------------------------------------------------------------------
void WifiServer::handleArmJoint()
{
    if (!armJoint) { sendError(503, "ARM_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;

    float sh = 0, el = 0; bool hasSh = false, hasEl = false;
    if (!floatArg("sh", sh, hasSh) || !floatArg("el", el, hasEl)) return;
    sendResult(armJoint(hasSh, sh, hasEl, el));
}

void WifiServer::handleArmBase()
{
    if (!armBase) { sendError(503, "ARM_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;
    float deg = 0;
    if (!requiredFloat("deg", deg)) return;
    sendResult(armBase(deg));
}

void WifiServer::handleArmHorizontal()
{
    if (!armHorizontal) { sendError(503, "ARM_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;
    float x = 0;
    if (!requiredFloat("x", x)) return;
    sendResult(armHorizontal(x));
}

void WifiServer::handleArmVertical()
{
    if (!armVertical) { sendError(503, "ARM_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;
    float z = 0;
    if (!requiredFloat("z", z)) return;
    sendResult(armVertical(z));
}

void WifiServer::handleArmPreset()
{
    if (!armPreset) { sendError(503, "ARM_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;
    float i = 0;
    if (!requiredFloat("i", i)) return;
    if (i != (float)(int)i) { sendError(400, "INVALID_ARGUMENT"); return; }     // whole numbers only
    sendResult(armPreset((int)i));
}

void WifiServer::handleChassisDrive()
{
    if (!chassisDrive) { sendError(503, "CHASSIS_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;

    float linearMps = 0, angularRadPerSec = 0;
    if (!requiredFloat("v", linearMps) || !requiredFloat("w", angularRadPerSec)) return;
    sendResult(chassisDrive(linearMps, angularRadPerSec));
}

void WifiServer::handleChassisStop()
{
    if (!chassisStop) { sendError(503, "CHASSIS_NOT_AVAILABLE"); return; }
    sendResult(chassisStop());
}

void WifiServer::handleChassisRotate()
{
    if (!chassisRotate) { sendError(503, "CHASSIS_NOT_AVAILABLE"); return; }
    if (!motionAllowed()) return;

    float headingDeg = 0, maxRateDegPerSec = 0;
    if (!requiredFloat("deg", headingDeg) || !requiredFloat("rate", maxRateDegPerSec)) return;
    sendResult(chassisRotate(headingDeg, maxRateDegPerSec));
}

void WifiServer::handleChassisDuty()
{
    if (!chassisDuty) { sendError(503, "CHASSIS_NOT_AVAILABLE"); return; }

    float maxDuty = 0;
    if (!requiredFloat("max", maxDuty)) return;
    if (maxDuty < 0.0f || maxDuty > 100.0f)
    {
        ApiResult r; r.http = 400; r.error = "INVALID_ARGUMENT"; r.hasAllowed = true; r.allowedMin = 0.0f; r.allowedMax = 100.0f;
        sendResult(r);
        return;
    }
    sendResult(chassisDuty(maxDuty));
}

// ---------------------------------------------------------------------------------------------
//  Software stop latch. While latched every motion command is refused (409). Reset does NOT resume
//  anything: the arm stays where it stopped until a new command arrives.
// ---------------------------------------------------------------------------------------------
void WifiServer::handleAutoStart()
{
    if (server.hasArg("mode"))
    {
        const String m = server.arg("mode");
        if (std::strcmp(m.c_str(), "planb") == 0 || std::strcmp(m.c_str(), "color") == 0)
        {
            handleAutoPlanBStart();
            return;
        }
        if (std::strcmp(m.c_str(), "full") != 0)
        {
            sendError(400, "INVALID_ARGUMENT");
            return;
        }
    }
    if (!autoStart) { sendError(501, "CHASSIS_NOT_IMPLEMENTED"); return; }
    if (!motionAllowed()) return;
    sendResult(autoStart());
}

void WifiServer::handleAutoPlanBStart()
{
    if (!autoPlanBStart) { sendError(501, "CHASSIS_NOT_IMPLEMENTED"); return; }
    if (!motionAllowed()) return;
    sendResult(autoPlanBStart());
}

void WifiServer::handleEstop(bool latch)
{
    estop = latch;
    if (estopFn) estopFn(latch);
    sendResult(ApiResult{});
}

void WifiServer::handleNotImplemented() { sendError(501, "CHASSIS_NOT_IMPLEMENTED"); }
