#pragma once
#include <WebServer.h>
#include <functional>
#include <cstdint>

// What the phone UI needs to know about the gripper. Filled by main (the control layer),
// so this communication layer never includes any control/driver header.
struct GripperStatus
{
    float widthMm;    // current (commanded, smoothed) jaw width
    float targetMm;   // where the gripper is heading
    float minMm;      // slider minimum  (fully closed)
    float maxMm;      // slider maximum  (fully open)
    int   angle;      // current servo angle, for debugging
    bool  moving;
};

// Wi-Fi access point + tiny HTTP server.
//   GET  /                        the control page (slider)
//   GET  /api/gripper/status      -> {"width":..,"target":..,"min":..,"max":..,"angle":..,"moving":..}
//   POST /api/gripper/width?mm=N  set the target width, replies with the same JSON as status
class WifiServer
{
    public:
        using GripperSetFn    = std::function<void(float)>;
        using GripperStatusFn = std::function<GripperStatus()>;

        explicit WifiServer(uint16_t port = 80);

        // Creates the ESP32's own network. Returns false if it could not start
        // (most common cause: password shorter than 8 characters).
        bool beginAccessPoint(const char* ssid, const char* password);

        void handleClient();   // call every loop(), never block in loop()

        void onGripperSet(GripperSetFn fn)       { gripperSet = std::move(fn); }
        void onGripperStatus(GripperStatusFn fn) { gripperStatus = std::move(fn); }

    private:
        WebServer       server;
        GripperSetFn    gripperSet;
        GripperStatusFn gripperStatus;

        void handleRoot();
        void handleGripperStatus();
        void handleGripperWidth();
        void sendGripperJson();
};
