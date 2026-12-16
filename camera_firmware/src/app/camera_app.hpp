#pragma once

#include "drivers/ov2640_driver.hpp"
#include "vision/color_block_detector.hpp"
#include "communication/rover_uart_link.hpp"
#include "communication/ota_manager.hpp"
#include "communication/debug_stream.hpp"

class CameraApp {
public:
    CameraApp() = default;

    void init();
    void update();

private:
    OV2640Driver _camera;
    ColorBlockDetector _detector;
    RoverUartLink _roverLink;
    OtaManager _ota;

    DebugStream _stream;

    uint32_t _lastDebugPrintMs = 0;
};