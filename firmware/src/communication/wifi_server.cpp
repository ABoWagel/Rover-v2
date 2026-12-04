#include "wifi_server.hpp"
#include <WiFi.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "web_ui_html.hpp"

WifiServer::WifiServer(uint16_t port) : server(port) {}

bool WifiServer::beginAccessPoint(const char* ssid, const char* password)
{
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(ssid, password)) return false;

    server.on("/",                    HTTP_GET,  [this]() { handleRoot(); });
    server.on("/api/gripper/status",  HTTP_GET,  [this]() { handleGripperStatus(); });
    server.on("/api/gripper/width",   HTTP_POST, [this]() { handleGripperWidth(); });
    server.onNotFound([this]() { server.send(404, "text/plain", "not found"); });
    server.begin();
    return true;
}

void WifiServer::handleClient() { server.handleClient(); }

void WifiServer::handleRoot()
{
    server.send(200, "text/html", WEB_UI_HTML);
}

void WifiServer::handleGripperStatus() { sendGripperJson(); }

void WifiServer::handleGripperWidth()
{
    if (!gripperSet) { server.send(503, "application/json", "{\"error\":\"gripper not available\"}"); return; }
    if (!server.hasArg("mm")) { server.send(400, "application/json", "{\"error\":\"missing mm\"}"); return; }

    // toFloat() turns garbage into 0.0 (= "close the gripper"), so parse strictly instead.
    const String text = server.arg("mm");
    char* end = nullptr;
    const float mm = strtof(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0' || !std::isfinite(mm))
    {
        server.send(400, "application/json", "{\"error\":\"mm must be a number\"}");
        return;
    }

    gripperSet(mm);          // GripperControl clamps it to [closed, open]
    sendGripperJson();
}

void WifiServer::sendGripperJson()
{
    if (!gripperStatus) { server.send(503, "application/json", "{\"error\":\"gripper not available\"}"); return; }

    const GripperStatus s = gripperStatus();
    char buf[160];
    snprintf(buf, sizeof(buf),
             "{\"width\":%.1f,\"target\":%.1f,\"min\":%.1f,\"max\":%.1f,\"angle\":%d,\"moving\":%s}",
             s.widthMm, s.targetMm, s.minMm, s.maxMm, s.angle, s.moving ? "true" : "false");
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", buf);
}
