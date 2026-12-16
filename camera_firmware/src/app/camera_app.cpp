#include "camera_app.hpp"
#include "communication/debug_stream.hpp"
#include <Arduino.h>

namespace {
    // Match your main Rover ESP32 SoftAP credentials for wireless OTA updates
    constexpr const char* WIFI_SSID     = "Rover-Gripper";
    constexpr const char* WIFI_PASS     = "rover1234";
    constexpr const char* OTA_HOSTNAME  = "rover-cam";

    // Print USB serial telemetry every 250 ms for bench calibration
    constexpr uint32_t DEBUG_PRINT_INTERVAL_MS = 250;

    const char* colorToString(BlockColor color) {
        switch (color) {
            case BlockColor::RED:   return "RED";
            case BlockColor::GREEN: return "GREEN";
            case BlockColor::BLUE:  return "BLUE";
            default:                return "NONE";
        }
    }
}

void CameraApp::init() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n=== Rover ESP32-CAM Vision Node Booting ===");

    _roverLink.init();
    _stream.init();

    // Register camera shutdown callback before OTA flash writes
    _ota.init(WIFI_SSID, WIFI_PASS, OTA_HOSTNAME, [this]() {
        _camera.deinit();
    });

    if (!_camera.init()) {
        Serial.println("[APP] CRITICAL: OV2640 init failed! Check ribbon cable and 5V supply.");
    }
}

void CameraApp::update() {
    // 1. Service wireless OTA updates
    _ota.update();
    _stream.update();

    if (!_camera.isInitialized()) {
        delay(10);
        return;
    }

    // 2. Capture frame -> detect block -> always release DMA buffer
    camera_fb_t* fb = _camera.captureFrame();
    if (fb == nullptr) {
        return;
    }

    const BlockDetection detection = _detector.detect(fb);
    _stream.pushFrame(fb, detection);
    _camera.releaseFrame(fb);

    // 3. Transmit compact 8-byte detection packet to main Rover ESP32
    _roverLink.sendDetection(detection);

    // 4. Periodic USB debug output for bench threshold calibration
    const uint32_t now = millis();
    if (now - _lastDebugPrintMs >= DEBUG_PRINT_INTERVAL_MS) {
        _lastDebugPrintMs = now;
        if (detection.found) {
            Serial.printf("[VISION] Color=%-5s | offsetX=%+.2f | area=%u px\n",
                          colorToString(detection.color),
                          detection.offsetX,
                          detection.area);
        } else {
            Serial.println("[VISION] No 5x5x5cm block detected");
        }
    }
}