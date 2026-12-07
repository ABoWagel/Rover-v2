#pragma once
enum { WIFI_AP = 2 };
struct WiFiClass { void mode(int) {} bool softAP(const char*, const char*) { return true; } };
static WiFiClass WiFi;
