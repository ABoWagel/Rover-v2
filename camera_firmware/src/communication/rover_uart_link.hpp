#pragma once

#include <Arduino.h>
#include <stdint.h>
#include "vision/color_block_detector.hpp"

#pragma pack(push, 1)
struct VisionPacket {
    uint8_t header   = 0xAA; // Frame sync byte
    uint8_t detected = 0;    // 1 if valid 5x5x5 cm block found, 0 otherwise
    uint8_t colorId  = 0;    // 0=NONE, 1=RED, 2=GREEN, 3=BLUE
    int16_t offsetX  = 0;    // Normalized lateral error [-1000, +1000]
    uint16_t area    = 0;    // Pixel count (proxy for distance)
    uint8_t checksum = 0;    // XOR of bytes [1..6]
};
#pragma pack(pop)

static_assert(sizeof(VisionPacket) == 8, "VisionPacket must be exactly 8 bytes");

class RoverUartLink {
public:
    explicit RoverUartLink(HardwareSerial& serialPort = Serial1);

    void init();
    void sendDetection(const BlockDetection& detection);

private:
    HardwareSerial& _serial;
    static uint8_t computeChecksum(const VisionPacket& pkt);
};