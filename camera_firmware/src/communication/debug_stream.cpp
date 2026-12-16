#include "debug_stream.hpp"
#include <WiFi.h>
#include <img_converters.h>
#include <cstring>

DebugStream::~DebugStream() {
    if (_scratchBuf != nullptr) {
        free(_scratchBuf);
        _scratchBuf = nullptr;
    }
    if (_jpgBuf != nullptr) {
        free(_jpgBuf);
        _jpgBuf = nullptr;
    }
}

void DebugStream::init() {
    _server.on("/", HTTP_GET, [this]() { handleRoot(); });
    _server.on("/frame.jpg", HTTP_GET, [this]() { handleCapture(); });
}

void DebugStream::update() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!_started) {
            _server.begin();
            _started = true;
            Serial.printf("[STREAM] Open http://%s/ in your browser\n",
                          WiFi.localIP().toString().c_str());
        }
        _server.handleClient();
    }
}

void DebugStream::pushFrame(const camera_fb_t* fb, const BlockDetection& det) {
    _lastDet = det;

    // Skip JPEG encoding completely unless a browser fetched a frame within the last 1 s
    if (!_started || fb == nullptr || fb->format != PIXFORMAT_RGB565 ||
        (millis() - _lastRequestMs > 1000)) {
        return;
    }

    // Allocate/resize persistent scratch buffer once to prevent heap fragmentation
    if (_scratchBuf == nullptr || _scratchLen < fb->len) {
        if (_scratchBuf != nullptr) {
            free(_scratchBuf);
        }
        _scratchBuf = static_cast<uint16_t*>(malloc(fb->len));
        if (_scratchBuf == nullptr) {
            _scratchLen = 0;
            return;
        }
        _scratchLen = fb->len;
    }

    std::memcpy(_scratchBuf, fb->buf, fb->len);
    drawCrosshairAndBox(_scratchBuf, fb->width, fb->height, det);

    if (_jpgBuf != nullptr) {
        free(_jpgBuf);
        _jpgBuf = nullptr;
        _jpgLen = 0;
    }

    // Quality 50 cuts Wi-Fi transfer payload in half while staying crisp at 160x120
    fmt2jpg(reinterpret_cast<uint8_t*>(_scratchBuf), fb->len,
            fb->width, fb->height, PIXFORMAT_RGB565, 50,
            &_jpgBuf, &_jpgLen);
}

void DebugStream::drawCrosshairAndBox(uint16_t* pixels, int w, int h, const BlockDetection& det) {
    // Draw horizontal ROI cutoff line in cyan (byte-swapped RGB565: 0x07FF -> 0xFF07)
    const int roiY = h / 7;
    for (int x = 0; x < w; ++x) {
        pixels[roiY * w + x] = 0xFF07;
    }

    if (!det.found) {
        return;
    }

    const int cx = static_cast<int>((det.offsetX * 0.5f + 0.5f) * w);
    const int cy = static_cast<int>((det.offsetY * 0.5f + 0.5f) * h);

    // Bright yellow crosshair (RGB565 0xFFE0 -> byte-swapped 0xE0FF)
    constexpr uint16_t YELLOW = 0xE0FF;
    for (int dx = -8; dx <= 8; ++dx) {
        const int px = cx + dx;
        if (px >= 0 && px < w && cy >= 0 && cy < h) {
            pixels[cy * w + px] = YELLOW;
        }
    }
    for (int dy = -8; dy <= 8; ++dy) {
        const int py = cy + dy;
        if (py >= 0 && py < h && cx >= 0 && cx < w) {
            pixels[py * w + cx] = YELLOW;
        }
    }
}

const char* DebugStream::colorName(BlockColor color) {
    switch (color) {
        case BlockColor::RED:   return "RED";
        case BlockColor::GREEN: return "GREEN";
        case BlockColor::BLUE:  return "BLUE";
        default:                return "NONE";
    }
}

void DebugStream::handleRoot() {
    _lastRequestMs = millis();
    static const char html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <title>Rover ESP32-CAM Vision</title>
  <style>
    body { background:#111; color:#eee; font-family:monospace; text-align:center; margin-top:24px; }
    img { width:480px; height:360px; image-rendering:pixelated; border:2px solid #444; background:#000; }
    #info { font-size:16px; margin-top:12px; }
  </style>
</head>
<body>
  <h2>ESP32-CAM 160x120 Vision Feed</h2>
  <img id="cam" alt="Live Feed" />
  <p id="info">Connecting...</p>
  <script>
    const img = document.getElementById('cam');
    const info = document.getElementById('info');
    let lastTime = performance.now();

    async function fetchNextFrame() {
      try {
        const res = await fetch('/frame.jpg?t=' + Date.now(), { cache: 'no-store' });
        if (!res.ok) {
          setTimeout(fetchNextFrame, 60);
          return;
        }
        const color = res.headers.get('X-Color') || 'NONE';
        const offsetX = res.headers.get('X-Offset-X') || '0.00';
        const area = res.headers.get('X-Area') || '0';
        const blob = await res.blob();
        const url = URL.createObjectURL(blob);

        img.onload = () => {
          URL.revokeObjectURL(url);
          const now = performance.now();
          const fps = (1000 / Math.max(1, now - lastTime)).toFixed(1);
          lastTime = now;
          info.textContent = `Color: ${color} | offsetX: ${offsetX} | area: ${area} px | ${fps} FPS`;
          fetchNextFrame();
        };
        img.src = url;
      } catch (e) {
        setTimeout(fetchNextFrame, 120);
      }
    }

    fetchNextFrame();
  </script>
</body>
</html>
)rawliteral";
    _server.send_P(200, "text/html", html);
}

void DebugStream::handleCapture() {
    _lastRequestMs = millis();

    if (_jpgBuf == nullptr || _jpgLen == 0) {
        _server.send(503, "text/plain", "Frame not ready");
        return;
    }

    char offsetBuf[16];
    char areaBuf[16];
    snprintf(offsetBuf, sizeof(offsetBuf), "%.2f", _lastDet.found ? _lastDet.offsetX : 0.0f);
    snprintf(areaBuf, sizeof(areaBuf), "%u", _lastDet.found ? _lastDet.area : 0);

    _server.sendHeader("Cache-Control", "no-store");
    _server.sendHeader("X-Color", _lastDet.found ? colorName(_lastDet.color) : "NONE");
    _server.sendHeader("X-Offset-X", offsetBuf);
    _server.sendHeader("X-Area", areaBuf);
    _server.send_P(200, "image/jpeg", reinterpret_cast<const char*>(_jpgBuf), _jpgLen);
}