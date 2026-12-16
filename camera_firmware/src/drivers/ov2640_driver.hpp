#pragma once

#include <esp_camera.h>

class OV2640Driver {
public:
    OV2640Driver() = default;

    // Initializes the OV2640 sensor using CamPins and VisionConfig
    bool init();

    // Safely de-initializes the camera (call before OTA flash writes)
    void deinit();

    // Captures a raw frame buffer; caller MUST call releaseFrame() when done
    camera_fb_t* captureFrame();

    // Returns the frame buffer back to the DMA pool
    void releaseFrame(camera_fb_t* fb);

    bool isInitialized() const { return _initialized; }

private:
    bool _initialized = false;
};