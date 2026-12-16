//   g++ -std=c++17 -Wall -Wextra -Isrc -Iinclude -Ihost_test/stubs host_test/motor_web_host_test.cpp src/drivers/dc_motor/dc_motor_driver.cpp -o host_test/motor_web_run
//   host_test/motor_web_run
#include <cstdio>
#include <map>
#include <string>
#include "WebServer.h"
#include "driver/ledc.h"
#include "../src/bench/motor_web_main.cpp"

int main()
{
    setup();

    server.request(HTTP_GET, "/", {});
    if (server.code != 200 || server.body.find("Four-motor bench") == std::string::npos)
    {
        std::puts("FAIL: bench page is served");
        return 1;
    }

    server.request(HTTP_GET, "/api/status", {});
    if (Pins::CHASSIS_PINS_CONFIGURED)
    {
        if (server.code != 200 || server.body.find("\"ready\":true") == std::string::npos)
        {
            std::puts("FAIL: configured pins enable motor test");
            return 1;
        }

        server.request(HTTP_POST, "/api/drive", {{"left", "10"}, {"right", "0"}});
        if (server.code != 200 || g_ledcDuty[LEDC_CHANNEL_0] == 0 || g_ledcDuty[LEDC_CHANNEL_1] != 0)
        {
            std::puts("FAIL: enabled bench accepts valid drive duty");
            return 1;
        }

        server.request(HTTP_POST, "/api/drive", {{"left", "30"}, {"right", "0"}});
        if (server.code != 400 || server.body.find("DUTY_LIMIT") == std::string::npos)
        {
            std::puts("FAIL: bench rejects duty above limit");
            return 1;
        }

        server.request(HTTP_POST, "/api/stop", {});
        if (server.code != 200 || g_ledcDuty[LEDC_CHANNEL_0] != 0 || g_ledcDuty[LEDC_CHANNEL_1] != 0)
        {
            std::puts("FAIL: stop brakes both sides");
            return 1;
        }

        std::puts("5 passed, 0 failed");
        return 0;
    }

    if (server.code != 200 || server.body.find("\"ready\":false") == std::string::npos)
    {
        std::puts("FAIL: placeholder pins leave motor test disabled");
        return 1;
    }

    server.request(HTTP_POST, "/api/drive", {{"left", "10"}, {"right", "0"}});
    if (server.code != 503 || server.body.find("MOTOR_PINS_NOT_CONFIGURED") == std::string::npos)
    {
        std::puts("FAIL: disabled bench rejects motor commands");
        return 1;
    }

    if (g_ledcDuty[LEDC_CHANNEL_0] != 0 || g_ledcDuty[LEDC_CHANNEL_1] != 0)
    {
        std::puts("FAIL: disabled bench leaves PWM outputs off");
        return 1;
    }

    std::puts("3 passed, 0 failed");
    return 0;
}
