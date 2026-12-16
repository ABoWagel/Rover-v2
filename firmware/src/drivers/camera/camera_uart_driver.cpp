#include "camera_uart_driver.hpp"
#include <Arduino.h>
#include <algorithm>
#include <cmath>

VisionPacketParser::VisionPacketParser(float distScaleMm) : distScaleMm(distScaleMm) {}

float VisionPacketParser::estimateDistanceMm(uint16_t areaPx, float distScaleMm)
{
    if (areaPx == 0 || distScaleMm <= 0.0f) return 0.0f;
    return distScaleMm / std::sqrt(static_cast<float>(areaPx));
}

bool VisionPacketParser::feed(uint8_t byte, uint32_t nowMs, VisionReading& out)
{
    if (pos == 0)
    {
        if (byte != HEADER_BYTE) return false;
        buf[pos++] = byte;
        return false;
    }

    buf[pos++] = byte;
    if (pos < PACKET_SIZE) return false;

    uint8_t cs = 0;
    for (size_t i = 1; i < PACKET_SIZE - 1; ++i) cs ^= buf[i];

    if (cs != buf[PACKET_SIZE - 1])
    {
        // Re-sync if a later byte inside the corrupted window was actually a header byte.
        size_t nextHdr = PACKET_SIZE;
        for (size_t i = 1; i < PACKET_SIZE; ++i)
        {
            if (buf[i] == HEADER_BYTE) { nextHdr = i; break; }
        }
        if (nextHdr < PACKET_SIZE)
        {
            const size_t rem = PACKET_SIZE - nextHdr;
            for (size_t i = 0; i < rem; ++i) buf[i] = buf[nextHdr + i];
            pos = rem;
        }
        else
        {
            pos = 0;
        }
        return false;
    }

    pos = 0;
    const bool det = (buf[1] != 0);
    const uint8_t cid = buf[2];
    const int16_t rawOffset = static_cast<int16_t>(static_cast<uint16_t>(buf[3]) |
                                                   (static_cast<uint16_t>(buf[4]) << 8));
    const uint16_t area = static_cast<uint16_t>(buf[5]) | (static_cast<uint16_t>(buf[6]) << 8);

    out.detected    = det && cid >= 1 && cid <= 3;
    out.color       = (cid <= 3) ? static_cast<VisionColor>(cid) : VisionColor::NONE;
    out.offsetX     = std::clamp(static_cast<float>(rawOffset) / 1000.0f, -1.0f, 1.0f);
    out.areaPx      = area;
    out.distanceMm  = out.detected ? estimateDistanceMm(area, distScaleMm) : 0.0f;
    out.timestampMs = nowMs;
    return true;
}

CameraUartDriver::CameraUartDriver(HardwareSerial& serial, uint8_t rxPin, uint32_t baud, float distScaleMm)
    : serial(serial), rxPin(rxPin), baud(baud), parser(distScaleMm)
{
}

void CameraUartDriver::init()
{
    serial.begin(baud, SERIAL_8N1, rxPin, -1);
    parser.reset();
    hasPacket = false;
    initialized = true;
}

void CameraUartDriver::update(uint32_t nowMs)
{
    if (!initialized) return;
    while (serial.available() > 0)
    {
        const int b = serial.read();
        if (b < 0) break;
        VisionReading parsed;
        if (parser.feed(static_cast<uint8_t>(b), nowMs, parsed))
        {
            current = parsed;
            hasPacket = true;
        }
    }
}

bool CameraUartDriver::isFresh(uint32_t nowMs, uint32_t maxAgeMs) const
{
    return initialized && hasPacket && (nowMs - current.timestampMs <= maxAgeMs);
}
