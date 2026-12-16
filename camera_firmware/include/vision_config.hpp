#pragma once
#include <stdint.h>
#include <esp_camera.h>

namespace VisionConfig {
    // Capture settings: 160x120 RGB565 (38.4 KB/frame, zero JPEG decode overhead)
    constexpr framesize_t FRAME_SIZE   = FRAMESIZE_QQVGA;
    constexpr pixformat_t PIXEL_FORMAT = PIXFORMAT_RGB565;
    constexpr int FRAME_WIDTH  = 160;
    constexpr int FRAME_HEIGHT = 120;

    // Ignore top ~15% of frame (walls/background above the mat)
    constexpr int ROI_START_Y = FRAME_HEIGHT / 7;

    // Lighting-invariant normalized chromaticity thresholds: r = R / (R + G + B)
    // Matte white floor sits around r ≈ g ≈ b ≈ 0.33
    constexpr int MIN_RGB_SUM   = 75;    // Reject deep shadows / black noise
    constexpr int MIN_CHROMA    = 45;    // max(R,G,B) - min(R,G,B) to reject matte white mat
    constexpr float RED_MIN_R   = 0.46f; // Normalized red dominance
    constexpr float GREEN_MIN_G = 0.43f; // Normalized green dominance
    constexpr float BLUE_MIN_B  = 0.44f; // Normalized blue dominance

    // 5 x 5 x 5 cm matte cube bounds at 160x120 (from ~100 cm far to ~15 cm pickup)
    constexpr uint16_t CUBE_MIN_AREA = 60;
    constexpr uint16_t CUBE_MAX_AREA = 2200;
    constexpr float CUBE_MIN_ASPECT  = 0.55f; // Roughly 1:1 square profile
    constexpr float CUBE_MAX_ASPECT  = 1.75f;
    constexpr float CUBE_MIN_FILL    = 0.50f; // Reject scattered noise
}