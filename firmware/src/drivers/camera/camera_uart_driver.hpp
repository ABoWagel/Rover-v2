#pragma once
#include <cstddef>
#include <cstdint>

class HardwareSerial;

enum class VisionColor : uint8_t
{
    NONE  = 0,
    RED   = 1,
    GREEN = 2,
    BLUE  = 3
};

inline const char* visionColorName(VisionColor c)
{
    switch (c)
    {
        case VisionColor::RED:   return "RED";
        case VisionColor::GREEN: return "GREEN";
        case VisionColor::BLUE:  return "BLUE";
        default:                 return "NONE";
    }
}

struct VisionReading
{
    bool        detected   = false;
    VisionColor color      = VisionColor::NONE;
    float       offsetX    = 0.0f;     // normalized [-1.0 .. +1.0], + = block is to the right in image
    uint16_t    areaPx     = 0;        // pixel count in 160x120 frame
    float       distanceMm = 0.0f;     // estimated distance from camera to block (0 if unavailable)
    uint32_t    timestampMs = 0;
};

// Pure byte-stream parser for the 8-byte VisionPacket sent by camera_firmware (header 0xAA + XOR checksum).
class VisionPacketParser
{
    public:
        static constexpr uint8_t HEADER_BYTE = 0xAA;
        static constexpr size_t  PACKET_SIZE = 8;

        explicit VisionPacketParser(float distScaleMm = 6650.0f);

        void  setDistanceScale(float scaleMm) { distScaleMm = scaleMm; }
        bool  feed(uint8_t byte, uint32_t nowMs, VisionReading& out);
        void  reset() { pos = 0; }

        static float estimateDistanceMm(uint16_t areaPx, float distScaleMm);

    private:
        uint8_t buf[PACKET_SIZE] = {};
        size_t  pos = 0;
        float   distScaleMm;
};

// ESP32 HardwareSerial wrapper around VisionPacketParser.
class CameraUartDriver
{
    public:
        CameraUartDriver(HardwareSerial& serial, uint8_t rxPin, uint32_t baud = 115200,
                         float distScaleMm = 6650.0f);

        void init();
        void update(uint32_t nowMs);

        bool                 isInitialized() const { return initialized; }
        bool                 isFresh(uint32_t nowMs, uint32_t maxAgeMs = 500) const;
        const VisionReading& latest() const { return current; }

    private:
        HardwareSerial&    serial;
        uint8_t            rxPin;
        uint32_t           baud;
        VisionPacketParser parser;
        VisionReading      current{};
        bool               initialized = false;
        bool               hasPacket   = false;
};
