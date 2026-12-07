#pragma once
// Minimal fake of the Arduino-ESP32 WebServer so the real WifiServer routes can be tested on a PC.
#include <cstring>
#include <functional>
#include <map>
#include <string>

struct String
{
    std::string s;
    String(const char* c = "") : s(c ? c : "") {}
    const char* c_str() const { return s.c_str(); }
};
enum HTTPMethod { HTTP_GET, HTTP_POST };

class WebServer
{
    public:
        using Handler = std::function<void()>;
        explicit WebServer(int = 80) {}

        void on(const char* uri, HTTPMethod m, Handler h) { routes[key(m, uri)] = h; }
        void onNotFound(Handler h) { notFound = h; }
        void begin() {}
        void handleClient() {}

        bool   hasArg(const char* n) { return args.count(n) > 0; }
        String arg(const char* n)    { return String(args.count(n) ? args[n].c_str() : ""); }
        void   sendHeader(const char*, const char*) {}
        void   send(int c, const char* t, const char* b) { code = c; type = t; body = b; }
        void   send_P(int c, const char* t, const char* b) { send(c, t, b); }

        // ---- test hook ----
        void request(HTTPMethod m, const std::string& uri, const std::map<std::string, std::string>& a)
        {
            args = a; code = 0; body.clear(); type.clear();
            auto it = routes.find(key(m, uri));
            if (it != routes.end()) it->second(); else notFound();
        }
        int code = 0; std::string body, type;

    private:
        static std::string key(HTTPMethod m, const std::string& u) { return std::string(m == HTTP_GET ? "G " : "P ") + u; }
        std::map<std::string, Handler> routes;
        Handler notFound;
        std::map<std::string, std::string> args;
};
