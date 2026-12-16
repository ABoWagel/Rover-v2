#include "ov2640_driver.hpp"
#include "camera_pins.hpp"
#include "vision_config.hpp"
#include <Arduino.h>

bool OV2640Driver::init() {
    if (_initialized) {
        return true;
    }

    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = CamPins::Y2;
    config.pin_d1       = CamPins::Y3;
    config.pin_d2       = CamPins::Y4;
    config.pin_d3       = CamPins::Y5;
    config.pin_d4       = CamPins::Y6;
    config.pin_d5       = CamPins::Y7;
    config.pin_d6       = CamPins::Y8;
    config.pin_d7       = CamPins::Y9;
    config.pin_xclk     = CamPins::XCLK;
    config.pin_pclk     = CamPins::PCLK;
    config.pin_vsync    = CamPins::VSYNC;
    config.pin_href     = CamPins::HREF;
    config.pin_sccb_sda = CamPins::SIOD;
    config.pin_sccb_scl = CamPins::SIOC;
    config.pin_pwdn     = CamPins::PWDN;
    config.pin_reset    = CamPins::RESET;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = VisionConfig::PIXEL_FORMAT;
    config.frame_size   = VisionConfig::FRAME_SIZE;
    config.jpeg_quality = 12; // Unused in RGB565, kept valid for driver init

    // Use PSRAM if available with 2 frame buffers + GRAB_LATEST to prevent stale frames
    if (psramFound()) {
        config.fb_count     = 2;
        config.fb_location  = CAMERA_FB_IN_PSRAM;
        config.grab_mode    = CAMERA_GRAB_LATEST;
    } else {
        config.fb_count     = 1;
        config.fb_location  = CAMERA_FB_IN_DRAM;
        config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
    }

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("[OV2640] Camera init failed: 0x%x\n", err);
        return false;
    }

    // Configure sensor for fluctuating indoor lighting
    sensor_t* s = esp_camera_sensor_get();
    if (s != nullptr) {
        s->set_whitebal(s, 1);       // Keep Auto White Balance active for lighting shifts
        s->set_awb_gain(s, 1);       // Enable AWB gain
        s->set_exposure_ctrl(s, 1);  // Keep Auto Exposure active
        s->set_gain_ctrl(s, 1);      // Keep Auto Gain active
        s->set_saturation(s, 1);     // Slight saturation boost (+1) helps separate matte cubes from white mat
    }

    _initialized = true;
    Serial.println("[OV2640] Initialized successfully (160x120 RGB565)");
    return true;
}

void OV2640Driver::deinit() {
    if (_initialized) {
        esp_camera_deinit();
        _initialized = false;
    }
}

camera_fb_t* OV2640Driver::captureFrame() {
    if (!_initialized) {
        return nullptr;
    }
    return esp_camera_fb_get();
}

void OV2640Driver::releaseFrame(camera_fb_t* fb) {
    if (fb != nullptr) {
        esp_camera_fb_return(fb);
    }
}