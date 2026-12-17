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

private:
    static constexpr int GRID_W = 16;
    static constexpr int GRID_H = 12;
    static constexpr int CELL_COUNT = GRID_W * GRID_H;
    static constexpr uint8_t CELL_MIN_PIXELS = 4;

    // Kept in instance/BSS rather than the ESP32 loopTask stack (~5.2 KB total)
    mutable uint8_t  _cellCount[3][CELL_COUNT]{};
    mutable uint16_t _cellSumX[3][CELL_COUNT]{};
    mutable uint16_t _cellSumY[3][CELL_COUNT]{};
    mutable uint8_t  _cellMinX[3][CELL_COUNT]{};
    mutable uint8_t  _cellMaxX[3][CELL_COUNT]{};
    mutable uint8_t  _cellMinY[3][CELL_COUNT]{};
    mutable uint8_t  _cellMaxY[3][CELL_COUNT]{};
};