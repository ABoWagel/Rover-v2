#pragma once

#include <Arduino.h>
#include <WebServer.h>
#include <esp_camera.h>
#include "vision/color_block_detector.hpp"

class DebugStream {
public:
    DebugStream() : _server(80) {}
    ~DebugStream();

    void init();
    void update();

    // Stores/encodes the latest frame only when a browser is actively viewing
    void pushFrame(const camera_fb_t* fb, const BlockDetection& det);

private:
    WebServer _server;
    bool _started = false;
    uint32_t _lastRequestMs = 0;

    uint16_t* _scratchBuf = nullptr;
    size_t _scratchLen    = 0;
    uint8_t* _jpgBuf      = nullptr;
    size_t _jpgLen        = 0;
    BlockDetection _lastDet;

    void handleRoot();
    void handleCapture();
    static void drawCrosshairAndBox(uint16_t* pixels, int w, int h, const BlockDetection& det);
    static const char* colorName(BlockColor color);
};