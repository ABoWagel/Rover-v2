#include "ota_manager.hpp"
#include <WiFi.h>
#include <ArduinoOTA.h>

void OtaManager::init(const char* ssid,
                      const char* password,
                      const char* hostname,
                      PreUpdateCallback onPreUpdate) {
    _onPreUpdate = onPreUpdate;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // Disable modem sleep to eliminate 100-300 ms HTTP/OTA latency spikes
    WiFi.setHostname(hostname);
    ArduinoOTA.setHostname(hostname);
    WiFi.begin(ssid, password);
    Serial.printf("[OTA] Connecting Wi-Fi STA to '%s'...\n", ssid);
}

void OtaManager::update() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!_otaStarted) {
            ArduinoOTA.onStart([this]() {
                Serial.println("[OTA] Firmware update starting...");
                if (_onPreUpdate) {
                    _onPreUpdate();  // Safely deinit camera DMA before flash write
                }
            });
            ArduinoOTA.onEnd([]() {
                Serial.println("\n[OTA] Update complete. Rebooting...");
            });
            ArduinoOTA.onError([](ota_error_t error) {
                Serial.printf("[OTA] Error[%u]\n", error);
            });
            ArduinoOTA.begin();
            _otaStarted = true;
            Serial.printf("[OTA] Ready at IP: %s (hostname: %s.local)\n",
                          WiFi.localIP().toString().c_str(),
                          ArduinoOTA.getHostname().c_str());
        }
        ArduinoOTA.handle();
    }
}