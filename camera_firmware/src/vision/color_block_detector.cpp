#include "color_block_detector.hpp"
#include "vision_config.hpp"
#include <algorithm>

BlockDetection ColorBlockDetector::detect(const camera_fb_t* fb) const {
    BlockDetection result;
    if (fb == nullptr || fb->format != PIXFORMAT_RGB565) {
        return result;
    }

    const uint16_t* pixels = reinterpret_cast<const uint16_t*>(fb->buf);
    const int width  = static_cast<int>(fb->width);
    const int height = static_cast<int>(fb->height);

    // Accumulators indexed by BlockColor (1 = RED, 2 = GREEN, 3 = BLUE)
    uint32_t count[4] = {0};
    uint32_t sumX[4]  = {0};
    uint32_t sumY[4]  = {0};
    int minX[4] = {width, width, width, width};
    int maxX[4] = {0};
    int minY[4] = {height, height, height, height};
    int maxY[4] = {0};

    // Single-pass pixel classification starting below the top wall ROI
    for (int y = VisionConfig::ROI_START_Y; y < height; ++y) {
        const int rowOffset = y * width;
        for (int x = 0; x < width; ++x) {
            uint16_t p = pixels[rowOffset + x];
            // OV2640 outputs big-endian RGB565 bytes; swap to little-endian
            p = static_cast<uint16_t>((p >> 8) | (p << 8));

            // Expand 5-6-5 channels to 0..255
            const int r = ((p >> 11) & 0x1F) << 3;
            const int g = ((p >> 5)  & 0x3F) << 2;
            const int b = (p & 0x1F)         << 3;

            const int sum = r + g + b;
            if (sum < VisionConfig::MIN_RGB_SUM) {
                continue; // Reject near-black noise
            }

            const int maxC = std::max({r, g, b});
            const int minC = std::min({r, g, b});
            const int chroma = maxC - minC;
            if (chroma < VisionConfig::MIN_CHROMA ||
                (chroma * 100) < (VisionConfig::MIN_REL_CHROMA_PCT * sum)) {
                continue; // Reject low-saturation white/gray/warm-white floor across lighting levels
            }

            // Second-highest channel: margin = (maxC - secondC) separates true RGB shades/gradients from neutrals
            const int secondC = sum - maxC - minC;
            const int margin100 = (maxC - secondC) * 100;

            uint8_t bucket = 0;
            if (r == maxC &&
                (r * 100) >= (VisionConfig::RED_MIN_R_PCT * sum) &&
                margin100 >= (VisionConfig::RED_MIN_MARGIN_PCT * sum)) {
                bucket = static_cast<uint8_t>(BlockColor::RED);
            } else if (g == maxC &&
                       (g * 100) >= (VisionConfig::GREEN_MIN_G_PCT * sum) &&
                       margin100 >= (VisionConfig::GREEN_MIN_MARGIN_PCT * sum)) {
                bucket = static_cast<uint8_t>(BlockColor::GREEN);
            } else if (b == maxC &&
                       (b * 100) >= (VisionConfig::BLUE_MIN_B_PCT * sum) &&
                       margin100 >= (VisionConfig::BLUE_MIN_MARGIN_PCT * sum)) {
                bucket = static_cast<uint8_t>(BlockColor::BLUE);
            }

            if (bucket > 0) {
                count[bucket]++;
                sumX[bucket] += static_cast<uint32_t>(x);
                sumY[bucket] += static_cast<uint32_t>(y);
                if (x < minX[bucket]) minX[bucket] = x;
                if (x > maxX[bucket]) maxX[bucket] = x;
                if (y < minY[bucket]) minY[bucket] = y;
                if (y > maxY[bucket]) maxY[bucket] = y;
            }
        }
    }

    // Pick the largest valid 5x5x5 cm cube candidate
    uint32_t bestArea = 0;
    uint8_t bestColor = 0;

    for (uint8_t c = 1; c <= 3; ++c) {
        const uint32_t area = count[c];
        if (area < VisionConfig::CUBE_MIN_AREA || area > VisionConfig::CUBE_MAX_AREA) {
            continue;
        }

        const int boxW = (maxX[c] - minX[c]) + 1;
        const int boxH = (maxY[c] - minY[c]) + 1;
        const float aspect    = static_cast<float>(boxW) / static_cast<float>(boxH);
        const float fillRatio = static_cast<float>(area) / static_cast<float>(boxW * boxH);

        if (aspect >= VisionConfig::CUBE_MIN_ASPECT &&
            aspect <= VisionConfig::CUBE_MAX_ASPECT &&
            fillRatio >= VisionConfig::CUBE_MIN_FILL) {
            if (area > bestArea) {
                bestArea  = area;
                bestColor = c;
            }
        }
    }

    if (bestColor > 0) {
        const float centroidX = static_cast<float>(sumX[bestColor]) / static_cast<float>(bestArea);
        const float centroidY = static_cast<float>(sumY[bestColor]) / static_cast<float>(bestArea);
        const float halfW     = static_cast<float>(width)  * 0.5f;
        const float halfH     = static_cast<float>(height) * 0.5f;

        result.found   = true;
        result.color   = static_cast<BlockColor>(bestColor);
        result.offsetX = (centroidX - halfW) / halfW; // [-1.0, +1.0]
        result.offsetY = (centroidY - halfH) / halfH; // [-1.0, +1.0]
        result.area    = static_cast<uint16_t>(bestArea);
    }

    return result;
}