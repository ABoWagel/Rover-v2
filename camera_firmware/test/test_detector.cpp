#include <unity.h>
#include <vector>
#include <cstdint>

// Include the implementation directly since test_build_src = no
#include "vision/color_block_detector.cpp"

namespace {
    constexpr int W = VisionConfig::FRAME_WIDTH;   // 160
    constexpr int H = VisionConfig::FRAME_HEIGHT;  // 120

    // Packs 8-bit R, G, B into big-endian RGB565 (matching OV2640 DMA buffer layout)
    uint16_t makeBigEndianRgb565(uint8_t r, uint8_t g, uint8_t b) {
        uint16_t rgb565 = static_cast<uint16_t>(
            ((r & 0xF8) << 8) |
            ((g & 0xFC) << 3) |
            (b >> 3)
        );
        return static_cast<uint16_t>((rgb565 >> 8) | (rgb565 << 8));
    }

    void fillFrame(std::vector<uint16_t>& buf, uint16_t color) {
        std::fill(buf.begin(), buf.end(), color);
    }

    void drawRect(std::vector<uint16_t>& buf, int x0, int y0, int boxW, int boxH, uint16_t color) {
        for (int y = y0; y < y0 + boxH && y < H; ++y) {
            for (int x = x0; x < x0 + boxW && x < W; ++x) {
                buf[y * W + x] = color;
            }
        }
    }
}

void test_white_floor_returns_none() {
    std::vector<uint16_t> pixels(W * H);
    fillFrame(pixels, makeBigEndianRgb565(240, 240, 240)); // Matte white mat

    camera_fb_t fb{
        reinterpret_cast<uint8_t*>(pixels.data()),
        pixels.size() * sizeof(uint16_t),
        W, H, PIXFORMAT_RGB565
    };

    ColorBlockDetector detector;
    BlockDetection res = detector.detect(&fb);

    TEST_ASSERT_FALSE(res.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::NONE), static_cast<uint8_t>(res.color));
}

void test_red_cube_right_of_center() {
    std::vector<uint16_t> pixels(W * H);
    fillFrame(pixels, makeBigEndianRgb565(235, 235, 235));

    // Draw a 20x20 red cube centered around x = 120 (right half of 160px frame)
    drawRect(pixels, 110, 50, 20, 20, makeBigEndianRgb565(210, 35, 35));

    camera_fb_t fb{
        reinterpret_cast<uint8_t*>(pixels.data()),
        pixels.size() * sizeof(uint16_t),
        W, H, PIXFORMAT_RGB565
    };

    ColorBlockDetector detector;
    BlockDetection res = detector.detect(&fb);

    TEST_ASSERT_TRUE(res.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::RED), static_cast<uint8_t>(res.color));
    TEST_ASSERT_EQUAL_UINT16(400, res.area);
    // Centroid X is 119.5 -> offsetX = (119.5 - 80) / 80 = +0.49375
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.494f, res.offsetX);
}

void test_dim_lighting_green_cube_still_detected() {
    std::vector<uint16_t> pixels(W * H);
    // Dimmed room: white floor drops to gray (110, 110, 110)
    fillFrame(pixels, makeBigEndianRgb565(110, 110, 110));

    // Dimmed green cube: sum = 160, chroma = 100, ng = 120/160 = 0.75
    drawRect(pixels, 30, 60, 18, 18, makeBigEndianRgb565(20, 120, 20));

    camera_fb_t fb{
        reinterpret_cast<uint8_t*>(pixels.data()),
        pixels.size() * sizeof(uint16_t),
        W, H, PIXFORMAT_RGB565
    };

    ColorBlockDetector detector;
    BlockDetection res = detector.detect(&fb);

    TEST_ASSERT_TRUE(res.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::GREEN), static_cast<uint8_t>(res.color));
    TEST_ASSERT_TRUE(res.offsetX < -0.45f);
}

void test_skinny_blue_wire_rejected_by_aspect_ratio() {
    std::vector<uint16_t> pixels(W * H);
    fillFrame(pixels, makeBigEndianRgb565(240, 240, 240));

    // 45x3 horizontal blue stripe (area = 135 >= 60, but aspect = 15.0 > 1.75)
    drawRect(pixels, 50, 70, 45, 3, makeBigEndianRgb565(30, 40, 220));

    camera_fb_t fb{
        reinterpret_cast<uint8_t*>(pixels.data()),
        pixels.size() * sizeof(uint16_t),
        W, H, PIXFORMAT_RGB565
    };

    ColorBlockDetector detector;
    BlockDetection res = detector.detect(&fb);

    TEST_ASSERT_FALSE(res.found);
}

void test_large_red_platform_accepted() {
    std::vector<uint16_t> pixels(W * H);
    // Warm-white mat should still be rejected while large platform passes
    fillFrame(pixels, makeBigEndianRgb565(240, 225, 210));

    // Large 80x55 red platform (area = 4400 px > old 2200 limit)
    drawRect(pixels, 40, 45, 80, 55, makeBigEndianRgb565(190, 45, 45));

    camera_fb_t fb{
        reinterpret_cast<uint8_t*>(pixels.data()),
        pixels.size() * sizeof(uint16_t),
        W, H, PIXFORMAT_RGB565
    };

    ColorBlockDetector detector;
    BlockDetection res = detector.detect(&fb);

    TEST_ASSERT_TRUE(res.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::RED), static_cast<uint8_t>(res.color));
    TEST_ASSERT_EQUAL_UINT16(4400, res.area);
}

void test_rgb_gradients_detected_across_shades() {
    std::vector<uint16_t> pixels(W * H);
    ColorBlockDetector detector;

    // 1) Vertical red gradient: dark shaded red -> vivid red -> light pastel red
    fillFrame(pixels, makeBigEndianRgb565(235, 235, 235));
    for (int y = 40; y < 70; ++y) {
        const uint8_t r = static_cast<uint8_t>(75 + (y - 40) * 5);
        const uint8_t gb = static_cast<uint8_t>(20 + (y - 40) * 4);
        drawRect(pixels, 65, y, 30, 1, makeBigEndianRgb565(r, gb, gb));
    }
    camera_fb_t fbR{reinterpret_cast<uint8_t*>(pixels.data()), pixels.size() * sizeof(uint16_t), W, H, PIXFORMAT_RGB565};
    BlockDetection resR = detector.detect(&fbR);
    TEST_ASSERT_TRUE(resR.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::RED), static_cast<uint8_t>(resR.color));
    TEST_ASSERT_EQUAL_UINT16(900, resR.area);

    // 2) Green gradient including dark shade and light green
    fillFrame(pixels, makeBigEndianRgb565(235, 235, 235));
    for (int y = 40; y < 70; ++y) {
        const uint8_t g = static_cast<uint8_t>(65 + (y - 40) * 5);
        const uint8_t rb = static_cast<uint8_t>(20 + (y - 40) * 3);
        drawRect(pixels, 65, y, 30, 1, makeBigEndianRgb565(rb, g, rb + 5));
    }
    camera_fb_t fbG{reinterpret_cast<uint8_t*>(pixels.data()), pixels.size() * sizeof(uint16_t), W, H, PIXFORMAT_RGB565};
    BlockDetection resG = detector.detect(&fbG);
    TEST_ASSERT_TRUE(resG.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::GREEN), static_cast<uint8_t>(resG.color));
    TEST_ASSERT_EQUAL_UINT16(900, resG.area);

    // 3) Blue gradient including dark navy and sky blue
    fillFrame(pixels, makeBigEndianRgb565(235, 235, 235));
    for (int y = 40; y < 70; ++y) {
        const uint8_t b = static_cast<uint8_t>(65 + (y - 40) * 5);
        const uint8_t r = static_cast<uint8_t>(18 + (y - 40) * 3);
        const uint8_t g = static_cast<uint8_t>(24 + (y - 40) * 3);
        drawRect(pixels, 65, y, 30, 1, makeBigEndianRgb565(r, g, b));
    }
    camera_fb_t fbB{reinterpret_cast<uint8_t*>(pixels.data()), pixels.size() * sizeof(uint16_t), W, H, PIXFORMAT_RGB565};
    BlockDetection resB = detector.detect(&fbB);
    TEST_ASSERT_TRUE(resB.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::BLUE), static_cast<uint8_t>(resB.color));
    TEST_ASSERT_EQUAL_UINT16(900, resB.area);
}

void test_distant_outlier_does_not_break_fill_ratio() {
    std::vector<uint16_t> pixels(W * H);
    fillFrame(pixels, makeBigEndianRgb565(235, 235, 235));

    // Real centered 24x24 red cube
    drawRect(pixels, 68, 50, 24, 24, makeBigEndianRgb565(205, 35, 35));
    // Distant 3x3 red reflection at far bottom-right corner
    drawRect(pixels, 152, 110, 3, 3, makeBigEndianRgb565(205, 35, 35));

    camera_fb_t fb{reinterpret_cast<uint8_t*>(pixels.data()), pixels.size() * sizeof(uint16_t), W, H, PIXFORMAT_RGB565};
    ColorBlockDetector detector;
    BlockDetection res = detector.detect(&fb);

    TEST_ASSERT_TRUE(res.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::RED), static_cast<uint8_t>(res.color));
    TEST_ASSERT_EQUAL_UINT16(576, res.area);
}

void test_centered_block_beats_peripheral_neighbor() {
    std::vector<uint16_t> pixels(W * H);
    fillFrame(pixels, makeBigEndianRgb565(235, 235, 235));

    // Centered green cube (24x24 = 576 px, offsetX ~ 0)
    drawRect(pixels, 68, 50, 24, 24, makeBigEndianRgb565(30, 195, 35));
    // Slightly larger peripheral red blob near far right edge (25x25 = 625 px, offsetX ~ +0.84)
    drawRect(pixels, 134, 50, 25, 25, makeBigEndianRgb565(205, 35, 35));

    camera_fb_t fb{reinterpret_cast<uint8_t*>(pixels.data()), pixels.size() * sizeof(uint16_t), W, H, PIXFORMAT_RGB565};
    ColorBlockDetector detector;
    BlockDetection res = detector.detect(&fb);

    TEST_ASSERT_TRUE(res.found);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(BlockColor::GREEN), static_cast<uint8_t>(res.color));
}

int main(int argc, char** argv) {
    UNITY_BEGIN();
    RUN_TEST(test_white_floor_returns_none);
    RUN_TEST(test_red_cube_right_of_center);
    RUN_TEST(test_dim_lighting_green_cube_still_detected);
    RUN_TEST(test_skinny_blue_wire_rejected_by_aspect_ratio);
    RUN_TEST(test_large_red_platform_accepted);
    RUN_TEST(test_rgb_gradients_detected_across_shades);
    RUN_TEST(test_distant_outlier_does_not_break_fill_ratio);
    RUN_TEST(test_centered_block_beats_peripheral_neighbor);
    return UNITY_END();
}