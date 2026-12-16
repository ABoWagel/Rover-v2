#pragma once

#include <esp_camera.h>
#include <stdint.h>

enum class BlockColor : uint8_t {
    NONE  = 0,
    RED   = 1,
    GREEN = 2,
    BLUE  = 3
};

struct BlockDetection {
    bool found       = false;
    BlockColor color = BlockColor::NONE;
    float offsetX    = 0.0f; // Normalized lateral error: -1.0 (far left) to +1.0 (far right)
    float offsetY    = 0.0f; // Normalized vertical position: -1.0 (top) to +1.0 (bottom)
    uint16_t area    = 0;    // Pixel count (proxy for distance)
};

class ColorBlockDetector {
public:
    ColorBlockDetector() = default;

    // Scans a 160x120 RGB565 frame buffer and returns the best matching 5x5x5 cm block
    BlockDetection detect(const camera_fb_t* fb) const;
};