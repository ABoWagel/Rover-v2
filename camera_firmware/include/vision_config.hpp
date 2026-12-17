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

    // Lighting-invariant chromaticity thresholds (integer percentage of R+G+B for fast ESP32 inner loop)
    // Matte white / warm-white floor sits around 31-35% per channel (<15% relative chroma)
    constexpr int MIN_RGB_SUM        = 50;    // Reject near-black noise while allowing shaded/dark gradients
    constexpr int MIN_CHROMA         = 22;    // max(R,G,B) - min(R,G,B) minimum absolute spread
    constexpr int MIN_REL_CHROMA_PCT = 15;    // (maxC - minC) * 100 / sum >= 15% rejects white/gray floor
    constexpr int RED_MIN_R_PCT      = 39;    // Minimum normalized R% for red shades & gradients
    constexpr int RED_MIN_MARGIN_PCT = 6;     // Minimum lead (R - max(G,B))% to separate red from orange/white
    constexpr int GREEN_MIN_G_PCT    = 38;    // Minimum normalized G% for green shades & gradients
    constexpr int GREEN_MIN_MARGIN_PCT = 5;   // Minimum lead (G - max(R,B))%
    constexpr int BLUE_MIN_B_PCT     = 38;    // Minimum normalized B% for blue shades & gradients
    constexpr int BLUE_MIN_MARGIN_PCT = 5;    // Minimum lead (B - max(R,G))%

    // 5 x 5 x 5 cm cube AND larger red/green/blue placement platforms at 160x120
    constexpr uint16_t CUBE_MIN_AREA = 60;
    constexpr uint16_t CUBE_MAX_AREA = 12000; // Accepts large up-close platforms & blocks (up to ~73% of ROI)
    constexpr float CUBE_MIN_ASPECT  = 0.40f; // Supports cubes and tall/wide platforms while rejecting thin wires
    constexpr float CUBE_MAX_ASPECT  = 2.50f;
    constexpr float CUBE_MIN_FILL    = 0.45f; // Reject scattered noise while tolerating highlights/shadows
}