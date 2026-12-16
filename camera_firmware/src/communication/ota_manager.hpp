#pragma once

#include <Arduino.h>
#include <functional>

class OtaManager {
public:
    using PreUpdateCallback = std::function<void()>;

    OtaManager() = default;

    void init(const char* ssid,
              const char* password,
              const char* hostname = "rover-cam",
              PreUpdateCallback onPreUpdate = nullptr);

    void update();
    bool isConnected() const;

private:
    bool _otaStarted = false;
    PreUpdateCallback _onPreUpdate = nullptr;
};