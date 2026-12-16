#pragma once
enum { WIFI_AP = 2 };
struct HostIPAddress
{
    const char* c_str() const { return "192.168.4.1"; }
    HostIPAddress toString() const { return *this; }
};
struct WiFiClass
{
    void mode(int) {}
    bool softAP(const char*, const char*) { return true; }
    HostIPAddress softAPIP() const { return {}; }
};
static WiFiClass WiFi;
