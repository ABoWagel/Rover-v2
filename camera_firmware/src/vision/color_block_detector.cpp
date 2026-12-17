#include "color_block_detector.hpp"
#include "vision_config.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

BlockDetection ColorBlockDetector::detect(const camera_fb_t* fb) const {
    BlockDetection result;
    if (fb == nullptr || fb->format != PIXFORMAT_RGB565 || fb->buf == nullptr ||
        fb->width == 0 || fb->height == 0) {
        return result;
    }

    const uint16_t* pixels = reinterpret_cast<const uint16_t*>(fb->buf);
    const int width  = static_cast<int>(fb->width);
    const int height = static_cast<int>(fb->height);
    const int roiStartY = std::min(height, VisionConfig::ROI_START_Y);
    const int cellW = std::max(1, (width + GRID_W - 1) / GRID_W);
    const int cellH = std::max(1, (height + GRID_H - 1) / GRID_H);

    std::memset(_cellCount, 0, sizeof(_cellCount));
    std::memset(_cellSumX, 0, sizeof(_cellSumX));
    std::memset(_cellSumY, 0, sizeof(_cellSumY));

    // Single-pass pixel classification into a coarse 16x12 grid so distant specks or another
    // red object cannot stretch the global bounding box and kill fillRatio.
    for (int y = roiStartY; y < height; ++y) {
        const int rowOffset = y * width;
        const int cy = std::min(GRID_H - 1, y / cellH);
        const int cellRow = cy * GRID_W;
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
                const uint8_t ci = static_cast<uint8_t>(bucket - 1);
                const int cx = std::min(GRID_W - 1, x / cellW);
                const int idx = cellRow + cx;
                const uint8_t ux = static_cast<uint8_t>(std::min(255, x));
                const uint8_t uy = static_cast<uint8_t>(std::min(255, y));

                if (_cellCount[ci][idx] == 0) {
                    _cellMinX[ci][idx] = ux;
                    _cellMaxX[ci][idx] = ux;
                    _cellMinY[ci][idx] = uy;
                    _cellMaxY[ci][idx] = uy;
                } else {
                    if (ux < _cellMinX[ci][idx]) _cellMinX[ci][idx] = ux;
                    if (ux > _cellMaxX[ci][idx]) _cellMaxX[ci][idx] = ux;
                    if (uy < _cellMinY[ci][idx]) _cellMinY[ci][idx] = uy;
                    if (uy > _cellMaxY[ci][idx]) _cellMaxY[ci][idx] = uy;
                }

                if (_cellCount[ci][idx] < 255) {
                    _cellCount[ci][idx]++;
                }
                _cellSumX[ci][idx] += static_cast<uint16_t>(x);
                _cellSumY[ci][idx] += static_cast<uint16_t>(y);
            }
        }
    }

    // 8-connected cluster grouping over active cells per color
    float bestScore = 0.0f;
    uint32_t bestArea = 0;
    uint32_t bestSumX = 0;
    uint32_t bestSumY = 0;
    uint8_t bestColor = 0;

    const float halfW = static_cast<float>(width)  * 0.5f;
    const float halfH = static_cast<float>(height) * 0.5f;

    for (uint8_t ci = 0; ci < 3; ++ci) {
        bool visited[CELL_COUNT]{};
        uint8_t queue[CELL_COUNT]{};

        for (int startIdx = 0; startIdx < CELL_COUNT; ++startIdx) {
            if (visited[startIdx] || _cellCount[ci][startIdx] < CELL_MIN_PIXELS) {
                continue;
            }

            int head = 0;
            int tail = 0;
            queue[tail++] = static_cast<uint8_t>(startIdx);
            visited[startIdx] = true;

            uint32_t area = 0;
            uint32_t sumX = 0;
            uint32_t sumY = 0;
            int minX = width;
            int maxX = 0;
            int minY = height;
            int maxY = 0;

            while (head < tail) {
                const int idx = queue[head++];
                area += _cellCount[ci][idx];
                sumX += _cellSumX[ci][idx];
                sumY += _cellSumY[ci][idx];
                if (_cellMinX[ci][idx] < minX) minX = _cellMinX[ci][idx];
                if (_cellMaxX[ci][idx] > maxX) maxX = _cellMaxX[ci][idx];
                if (_cellMinY[ci][idx] < minY) minY = _cellMinY[ci][idx];
                if (_cellMaxY[ci][idx] > maxY) maxY = _cellMaxY[ci][idx];

                const int gx = idx % GRID_W;
                const int gy = idx / GRID_W;
                for (int dy = -1; dy <= 1; ++dy) {
                    const int ny = gy + dy;
                    if (ny < 0 || ny >= GRID_H) continue;
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        const int nx = gx + dx;
                        if (nx < 0 || nx >= GRID_W) continue;
                        const int nIdx = ny * GRID_W + nx;
                        if (!visited[nIdx] && _cellCount[ci][nIdx] >= CELL_MIN_PIXELS) {
                            visited[nIdx] = true;
                            queue[tail++] = static_cast<uint8_t>(nIdx);
                        }
                    }
                }
            }

            if (area < VisionConfig::CUBE_MIN_AREA || area > VisionConfig::CUBE_MAX_AREA) {
                continue;
            }

            const int boxW = (maxX - minX) + 1;
            const int boxH = (maxY - minY) + 1;
            const float aspect    = static_cast<float>(boxW) / static_cast<float>(boxH);
            const float fillRatio = static_cast<float>(area) / static_cast<float>(boxW * boxH);

            if (aspect >= VisionConfig::CUBE_MIN_ASPECT &&
                aspect <= VisionConfig::CUBE_MAX_ASPECT &&
                fillRatio >= VisionConfig::CUBE_MIN_FILL) {
                const float centroidX = static_cast<float>(sumX) / static_cast<float>(area);
                const float offsetX   = (centroidX - halfW) / halfW;
                // Prefer the cube directly in front of the camera if a neighbor edge is also visible
                const float score     = static_cast<float>(area) * (1.15f - 0.35f * std::fabs(offsetX));
                if (score > bestScore) {
                    bestScore = score;
                    bestArea  = area;
                    bestSumX  = sumX;
                    bestSumY  = sumY;
                    bestColor = static_cast<uint8_t>(ci + 1);
                }
            }
        }
    }

    if (bestColor > 0) {
        const float centroidX = static_cast<float>(bestSumX) / static_cast<float>(bestArea);
        const float centroidY = static_cast<float>(bestSumY) / static_cast<float>(bestArea);

        result.found   = true;
        result.color   = static_cast<BlockColor>(bestColor);
        result.offsetX = (centroidX - halfW) / halfW; // [-1.0, +1.0]
        result.offsetY = (centroidY - halfH) / halfH; // [-1.0, +1.0]
        result.area    = static_cast<uint16_t>(bestArea);
    }

    return result;
}