#include "rover_uart_link.hpp"
#include "camera_pins.hpp"
#include <algorithm>
#include <cmath>

RoverUartLink::RoverUartLink(HardwareSerial& serialPort)
    : _serial(serialPort) {}

void RoverUartLink::init() {
    _serial.begin(
        CamPins::ROVER_UART_BAUD,
        SERIAL_8N1,
        CamPins::ROVER_UART_RX,
        CamPins::ROVER_UART_TX
    );
    Serial.printf("[UART] Rover link initialized on TX GPIO %d @ %lu baud\n",
                  CamPins::ROVER_UART_TX, CamPins::ROVER_UART_BAUD);
}

void RoverUartLink::sendDetection(const BlockDetection& detection) {
    VisionPacket pkt;
    pkt.header   = 0xAA;
    pkt.detected = detection.found ? 1 : 0;
    pkt.colorId  = static_cast<uint8_t>(detection.color);

    // Scale [-1.0f, +1.0f] to [-1000, +1000] fixed-point integer
    const float clampedX = std::max(-1.0f, std::min(1.0f, detection.offsetX));
    pkt.offsetX = static_cast<int16_t>(std::lround(clampedX * 1000.0f));
    pkt.area    = detection.area;
    pkt.checksum = computeChecksum(pkt);

    _serial.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

uint8_t RoverUartLink::computeChecksum(const VisionPacket& pkt) {
    const uint8_t* raw = reinterpret_cast<const uint8_t*>(&pkt);
    uint8_t cs = 0;
    // XOR payload bytes (skip index 0 header and index 7 checksum)
    for (size_t i = 1; i < sizeof(VisionPacket) - 1; ++i) {
        cs ^= raw[i];
    }
    return cs;
}