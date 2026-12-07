// PC bridge: serves the REAL firmware routes (WifiServer + ArmApi + ArmControl + servo driver, with fake LEDC)
// over plain HTTP, so the phone page can be tried in a desktop browser against the firmware logic.
//   g++ -std=c++17 -O1 -Isrc -Iinclude -Ihost_test/stubs host_test/http_bridge.cpp src/communication/wifi_server.cpp src/communication/api_json.cpp src/control/arm_api.cpp src/control/arm_control.cpp src/drivers/servo_motor/servo_motor_driver.cpp -o host_test/http_bridge
//   ./host_test/http_bridge [port=8080] [--unconfirmed]      then open http://localhost:8080
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#define private public
#include "communication/wifi_server.hpp"
#undef private
#include "control/arm_api.hpp"

static uint32_t millisNow()
{
    using namespace std::chrono;
    return (uint32_t)duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
static std::string urlDecode(const std::string& s)
{
    std::string o;
    for (size_t i = 0; i < s.size(); ++i)
    {
        if (s[i] == '+') o += ' ';
        else if (s[i] == '%' && i + 2 < s.size()) { o += (char)std::strtol(s.substr(i + 1, 2).c_str(), nullptr, 16); i += 2; }
        else o += s[i];
    }
    return o;
}

int main(int argc, char** argv)
{
    int port = 8080; bool confirmed = true;
    for (int i = 1; i < argc; ++i) { if (!std::strcmp(argv[i], "--unconfirmed")) confirmed = false; else port = std::atoi(argv[i]); }

    auto cfg = ArmParams::defaultConfig(); cfg.geometry.confirmed = confirmed; cfg.bootStaggerMs = 0;
    auto mk = [&](int j, int ch) { ServoConfig c = makeArmServoConfig(cfg.joints[j]); c.channel = (int8_t)ch; return c; };
    ServoMotorDriver b(mk(0, 5)), s(mk(1, 6)), e(mk(2, 7));
    ArmControl arm(b, s, e, cfg);
    arm.init();

    float gw = 60, gt = 60;
    WifiServer web;
    web.onGripperSet([&](float mm) { gt = std::min(82.5f, std::max(48.5f, mm)); });
    web.onGripperStatus([&]() -> GripperStatus { return { gw, gt, 48.5f, 82.5f, 0, gw != gt }; });
    web.onArmJoint     ([&](bool hs, float sh, bool he, float el) { return ArmApi::joint(arm, hs, sh, he, el); });
    web.onArmBase      ([&](float d) { return ArmApi::base(arm, d); });
    web.onArmHorizontal([&](float x) { return ArmApi::horizontal(arm, x); });
    web.onArmVertical  ([&](float z) { return ArmApi::vertical(arm, z); });
    web.onArmPreset    ([&](int i)   { return ArmApi::preset(arm, i); });
    web.onArmStatus    ([&](bool l)  { return ArmApi::telemetry(arm, l); });
    web.onEstop        ([&](bool latched) { if (latched) { arm.stop(); gt = gw; } });
    web.registerRoutes();

    int srv = socket(AF_INET, SOCK_STREAM, 0), one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = htons((uint16_t)port);
    if (bind(srv, (sockaddr*)&a, sizeof(a)) || listen(srv, 8)) { std::perror("bind/listen"); return 1; }
    std::printf("firmware bridge on http://localhost:%d  (geometry %s)\n", port, confirmed ? "confirmed" : "NOT confirmed");
    std::fflush(stdout);

    for (;;)
    {
        fd_set fds; FD_ZERO(&fds); FD_SET(srv, &fds);
        timeval tv{0, 5000};
        if (select(srv + 1, &fds, nullptr, nullptr, &tv) > 0)
        {
            int c = accept(srv, nullptr, nullptr);
            char buf[4096]; ssize_t n = recv(c, buf, sizeof(buf) - 1, 0);
            if (n > 0)
            {
                buf[n] = 0;
                char method[8] = {0}, target[1024] = {0};
                std::sscanf(buf, "%7s %1023s", method, target);
                std::string path = target, query; size_t q = path.find('?');
                if (q != std::string::npos) { query = path.substr(q + 1); path = path.substr(0, q); }
                std::map<std::string, std::string> args;
                for (size_t p = 0; p < query.size();)
                {
                    size_t amp = query.find('&', p); if (amp == std::string::npos) amp = query.size();
                    std::string kv = query.substr(p, amp - p); size_t eq = kv.find('=');
                    args[urlDecode(kv.substr(0, eq))] = eq == std::string::npos ? "" : urlDecode(kv.substr(eq + 1));
                    p = amp + 1;
                }
                web.server.request(!std::strcmp(method, "GET") ? HTTP_GET : HTTP_POST, path, args);
                const std::string& body = web.server.body;
                char head[256];
                int hl = std::snprintf(head, sizeof(head), "HTTP/1.1 %d X\r\nContent-Type: %s\r\nContent-Length: %zu\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                                       web.server.code, web.server.type.c_str(), body.size());
                send(c, head, (size_t)hl, 0); send(c, body.data(), body.size(), 0);
            }
            close(c);
        }
        const uint32_t now = millisNow();
        arm.update(now);
        if (gw != gt) gw += std::max(-0.6f, std::min(0.6f, gt - gw));
    }
}
