#pragma once

#include <stddef.h>
#include <stdint.h>

enum pixformat_t {
    PIXFORMAT_RGB565 = 0,
    PIXFORMAT_JPEG   = 1
};

enum framesize_t {
    FRAMESIZE_QQVGA = 0,
    FRAMESIZE_QVGA  = 1
};

struct camera_fb_t {
    uint8_t* buf        = nullptr;
    size_t len          = 0;
    size_t width        = 0;
    size_t height       = 0;
    pixformat_t format  = PIXFORMAT_RGB565;
};