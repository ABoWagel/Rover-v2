#include <Arduino.h>
#include "app/camera_app.hpp"

CameraApp app;

void setup() {
    app.init();
}

void loop() {
    app.update();
}
















// #include "WebServer.h"
// #include "WiFi.h"
// #include "esp32cam.h"

// const char* WIFI_SSID = "SSID";
// const char* WIFI_PASS = "PASSWORD";
// const char* STREAM_URL = "/cam.mjpeg";

// static auto RES = esp32cam::Resolution::find(640, 480);

// // Standard ESP32-S3-CAM (Freenove / ESP32S3_EYE) GPIO pin mapping
// constexpr esp32cam::Pins Esp32S3CamPins{
//     D0: 11,
//     D1: 9,
//     D2: 8,
//     D3: 10,
//     D4: 12,
//     D5: 18,
//     D6: 17,
//     D7: 16,
//     XCLK: 15,
//     PCLK: 13,
//     VSYNC: 6,
//     HREF: 7,
//     SDA: 4,
//     SCL: 5,
//     RESET: -1,
//     PWDN: -1,
// };

// WebServer server(80);

// // Streams continuous MJPEG video over a single persistent HTTP connection
// void handleMjpeg() {
//   if (!esp32cam::Camera.changeResolution(RES)) {
//     Serial.println("CAN'T SET RESOLUTION!");
//   }

//   Serial.println("STREAM START");
//   WiFiClient client = server.client();
//   auto startTime = millis();
//   int frameCount = esp32cam::Camera.streamMjpeg(client);
//   auto duration = millis() - startTime;

//   Serial.printf("STREAM END: %d frames in %lums (%.1f FPS)\n",
//                 frameCount, duration,
//                 frameCount * 1000.0f / (duration > 0 ? duration : 1));
// }

// void initCamera() {
//   using namespace esp32cam;
//   Config cfg;
//   cfg.setPins(Esp32S3CamPins);
//   cfg.setResolution(RES);
//   cfg.setBufferCount(2);
//   cfg.setJpeg(75); 

//   bool ok = Camera.begin(cfg);
//   Serial.println(ok ? "CAMERA OK" : "CAMERA FAIL");
// }

// void initWifi() {
//   WiFi.persistent(false);
//   WiFi.mode(WIFI_STA);
//   WiFi.begin(WIFI_SSID, WIFI_PASS);
//   while (WiFi.status() != WL_CONNECTED) {
//     delay(250);
//   }
//   Serial.printf("Stream ready at: http://%s%s\n",
//                 WiFi.localIP().toString().c_str(), STREAM_URL);
// }

// void initServer() {
//   server.on(STREAM_URL, handleMjpeg);
//   server.begin();
// }

// void setup() {
//   Serial.begin(115200);
//   initWifi();
//   initCamera();
//   initServer();
// }

// void loop() {
//   server.handleClient();
// }