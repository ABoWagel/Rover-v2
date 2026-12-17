// Tests the REAL WifiServer routes + ArmApi + ArmControl + servo driver on a PC (fake WebServer / WiFi / LEDC).
//   cd firmware
//   g++ -std=c++17 -Wall -Isrc -Iinclude -Ihost_test/stubs host_test/api_host_test.cpp src/communication/wifi_server.cpp src/communication/api_json.cpp src/control/arm_api.cpp src/control/arm_control.cpp src/drivers/servo_motor/servo_motor_driver.cpp -o host_test/api_run
//   ./host_test/api_run
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <functional>
#include <vector>
#include <algorithm>
#define private public           // lets the test drive WifiServer::server directly
#include "communication/wifi_server.hpp"
#undef private
#include "communication/api_json.hpp"
#include "control/arm_api.hpp"

static int passed = 0, failed = 0;
#define CHECK(cond, ...) do { if (cond) { ++passed; } else { ++failed; std::printf("  FAIL (line %d): ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
using Args = std::map<std::string, std::string>;

static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }
// number right after 'key' (e.g. "\"h\":[" -> first value); NAN if missing
static float numAfter(const std::string& s, const char* key, int skip = 0)
{
    size_t p = s.find(key); if (p == std::string::npos) return NAN;
    p += std::strlen(key);
    for (; skip > 0; --skip) { p = s.find(',', p); if (p == std::string::npos) return NAN; ++p; }
    return std::strtof(s.c_str() + p, nullptr);
}
static void dump(const char* label, const std::string& body) { std::printf("JSON:%s|%s\n", label, body.c_str()); }

struct Rig
{
    ArmParams::ArmConfig cfg;
    ServoMotorDriver b, s, e;
    ArmControl       arm;
    WifiServer       web;
    uint32_t         now = 0;
    float            gripW = 60, gripT = 60;
    float            chassisV = 0, chassisW = 0, chassisHeading = 0, chassisTarget = 0, chassisDuty = 100.0f;
    bool             chassisRotating = false;

    static ServoConfig mk(const ArmParams::ArmJointParams& j, int ch) { ServoConfig c = makeArmServoConfig(j); c.channel = (int8_t)ch; return c; }
    static ArmParams::ArmConfig make(bool confirmed) { auto c = ArmParams::defaultConfig(); c.geometry.confirmed = confirmed; c.bootStaggerMs = 0;
        c.geometry.elbowAbsolute = false; c.geometry.forearmLengthMm = 250.0f;                     // legacy tests: relative elbow, 250 mm forearm,
    c.geometry.toolOffsetReachMm = 0.0f; c.geometry.toolOffsetHeightMm = 0.0f;                // no tool offset
    c.joints[1] = ArmParams::ArmJointParams{ 21, 500, 2400, 0.0f, 180.0f, -20.0f, 110.0f, 30.0f, +1, 40.0f, 1.0f };   // 1:1 shoulder
    c.joints[2] = ArmParams::ArmJointParams{ 22, 500, 2400, 0.0f, 180.0f,   0.0f, 140.0f, 10.0f, +1, 50.0f, 1.0f };   // elbow = bend 0..140
    c.stowAngles = { 100.0f, 130.0f }; c.carryAngles = { 60.0f, 90.0f }; c.rotateAngles = { 90.0f, 120.0f };
    c.bootAngles = c.stowAngles;
        return c; }

    explicit Rig(bool confirmed = true)
        : cfg(make(confirmed)), b(mk(cfg.joints[0], 5)), s(mk(cfg.joints[1], 6)), e(mk(cfg.joints[2], 7)), arm(b, s, e, cfg)
    {
        arm.init(); arm.update(now);
        // same wiring as src/bench/arm_web_main.cpp
        web.onGripperSet([this](float mm) { gripT = std::min(82.5f, std::max(48.5f, mm)); });
        web.onGripperStatus([this]() -> GripperStatus { return { gripW, gripT, 48.5f, 82.5f, 0, gripW != gripT }; });
        web.onArmJoint     ([this](bool hs, float sh, bool he, float el) { return ArmApi::joint(arm, hs, sh, he, el); });
        web.onArmBase      ([this](float d) { return ArmApi::base(arm, d); });
        web.onArmHorizontal([this](float x) { return ArmApi::horizontal(arm, x); });
        web.onArmVertical  ([this](float z) { return ArmApi::vertical(arm, z); });
        web.onArmPreset    ([this](int i)   { return ArmApi::preset(arm, i); });
        web.onArmStatus    ([this](bool l)  { return ArmApi::telemetry(arm, l); });
        web.onChassisDrive ([this](float v, float w) { chassisV = v; chassisW = w; return ApiResult{}; });
        web.onChassisStop  ([this]() { chassisV = chassisW = 0; chassisRotating = false; return ApiResult{}; });
        web.onChassisRotate([this](float deg, float) { chassisTarget = deg; chassisRotating = true; return ApiResult{}; });
        web.onChassisDuty  ([this](float d) { chassisDuty = d; return ApiResult{}; });
        web.onChassisStatus([this]() -> ChassisTelemetry { return {true, chassisHeading, chassisTarget, chassisRotating, chassisDuty}; });
        web.onEstop        ([this](bool latched) { if (latched) { arm.stop(); gripT = gripW; chassisV = chassisW = 0; chassisRotating = false; } });
        web.registerRoutes();
    }
    std::string get (const std::string& u, Args a = {}) { web.server.request(HTTP_GET,  u, a); last = web.server.code; return web.server.body; }
    std::string post(const std::string& u, Args a = {}) { web.server.request(HTTP_POST, u, a); last = web.server.code; return web.server.body; }
    int last = 0;
    void run(float sec, const std::function<void()>& each = {})
    {
        for (int i = 0; i < (int)(sec * 100); ++i) { now += 10; arm.update(now); if (gripW != gripT) gripW += std::max(-1.0f, std::min(1.0f, gripT - gripW)); if (each) each(); }
    }
    void settle() { run(40); }
};

static void test_parse_and_json()
{
    std::printf("[1] strict parsing + JSON builders\n");
    float v = -1;
    CHECK(parseFloatStrict("12.5", v) && v == 12.5f, "12.5");
    CHECK(parseFloatStrict("-3", v) && v == -3.0f, "-3");
    CHECK(!parseFloatStrict("", v) && !parseFloatStrict("abc", v) && !parseFloatStrict("12abc", v) && !parseFloatStrict("nan", v) && !parseFloatStrict("inf", v) && !parseFloatStrict(nullptr, v), "garbage rejected");
    StatusSnapshot full; full.hasGripper = full.hasArm = true; full.arm.valid = full.arm.geometryOk = full.arm.hasLimits = true;
    full.arm.shoulderDeg = -123.45f; full.arm.heightMax = 1234.56f; full.arm.reachMax = 1234.56f; full.arm.heightMin = -123.45f; full.arm.reachMin = -123.45f;
    char buf[640]; const int n = buildStatusJson(buf, sizeof(buf), full);
    CHECK(n > 0 && n < 560, "worst-case status JSON fits the 640 byte buffer with margin (%d bytes)", n);
    char tiny[20]; CHECK(buildStatusJson(tiny, sizeof(tiny), full) == -1, "too-small buffer is reported, not truncated silently");
    StatusSnapshot nan_; nan_.hasArm = true; nan_.arm.valid = true; nan_.arm.reachMm = NAN;
    buildStatusJson(buf, sizeof(buf), nan_); CHECK(has(buf, "\"reach\":null") && !has(buf, "nan"), "NaN becomes null");
}

static void test_page_status_basics()
{
    std::printf("[2] page, status, unknown routes\n");
    Rig r;
    std::string html = r.get("/");
    CHECK(r.last == 200 && has(html, "Rover Control") && has(html, "/api/arm/base"), "page served");
    std::string st = r.get("/api/status"); dump("status", st);
    CHECK(r.last == 200 && has(st, "\"mode\":\"manual\"") && has(st, "\"grip\":{") && has(st, "\"arm\":{") && has(st, "\"hdg\":0.00") && !has(st, "\"lim\""), "status has mode, chassis, gripper, arm, no limits by default");
    CHECK(std::fabs(numAfter(st, "\"sh\":") - 100) < 0.01f && std::fabs(numAfter(st, "\"el\":") - 130) < 0.01f && has(st, "\"geom\":true"), "arm at stow");
    std::string lim = r.get("/api/status", {{"lim", "1"}}); dump("status_lim", lim);
    CHECK(has(lim, "\"lim\":{\"h\":[") && has(lim, "\"r\":["), "lim=1 adds live limits");
    CHECK(numAfter(lim, "\"h\":[", 0) < numAfter(lim, "\"h\":[", 1) && numAfter(lim, "\"r\":[", 0) < numAfter(lim, "\"r\":[", 1), "limits are min < max");
    r.get("/nope"); CHECK(r.last == 404, "unknown route -> 404");
    r.get("/api/arm/joint"); CHECK(r.last == 404, "GET on a POST route -> 404");
    for (auto u : { "/api/chassis/drive", "/api/chassis/rotate" }) { std::string b = r.post(u); CHECK(r.last == 400 && has(b, "MISSING_ARGUMENT"), "%s rejects missing arguments", u); }
    std::string autoResult = r.post("/api/auto/start"); CHECK(r.last == 501 && has(autoResult, "CHASSIS_NOT_IMPLEMENTED"), "autonomous mode remains unimplemented");
}

static void test_chassis_endpoints()
{
    std::printf("[3] /api/chassis/drive + /api/chassis/rotate + e-stop\n");
    WifiServer unavailable;
    unavailable.registerRoutes();
    unavailable.server.request(HTTP_POST, "/api/chassis/drive", {{"v", "0"}, {"w", "0"}});
    CHECK(unavailable.server.code == 503 && has(unavailable.server.body, "CHASSIS_NOT_AVAILABLE"),
          "drive stays unavailable until an application registers a chassis callback");
    unavailable.server.request(HTTP_POST, "/api/chassis/duty", {{"max", "50"}});
    CHECK(unavailable.server.code == 503 && has(unavailable.server.body, "CHASSIS_NOT_AVAILABLE"),
          "duty stays unavailable until an application registers a chassis callback");

    Rig r;
    std::string b = r.post("/api/chassis/drive", {{"v", "0.25"}, {"w", "-0.5"}});
    CHECK(r.last == 200 && std::fabs(r.chassisV - 0.25f) < 0.001f && std::fabs(r.chassisW + 0.5f) < 0.001f, "drive callback receives SI velocities");
    b = r.post("/api/chassis/rotate", {{"deg", "90"}, {"rate", "45"}});
    CHECK(r.last == 200 && std::fabs(r.chassisTarget - 90) < 0.001f, "rotate callback receives heading target");
    b = r.post("/api/chassis/stop");
    CHECK(r.last == 200 && r.chassisV == 0 && r.chassisW == 0 && !r.chassisRotating, "stop callback cancels drive and rotation");
    b = r.post("/api/chassis/duty", {{"max", "40"}});
    CHECK(r.last == 200 && std::fabs(r.chassisDuty - 40.0f) < 0.001f, "duty callback updates max duty");
    std::string dst = r.get("/api/status");
    CHECK(has(dst, "\"duty\":40.00"), "status reports current max duty limit");
    b = r.post("/api/chassis/duty", {{"max", "120"}});
    CHECK(r.last == 400 && has(b, "INVALID_ARGUMENT") && has(b, "[0.00,100.00]"), "duty above 100 refused");
    b = r.post("/api/chassis/duty", {{"max", "-5"}});
    CHECK(r.last == 400 && has(b, "INVALID_ARGUMENT"), "negative duty refused");
    b = r.post("/api/chassis/duty");
    CHECK(r.last == 400 && has(b, "MISSING_ARGUMENT"), "missing max duty refused");
    b = r.post("/api/chassis/drive", {{"v", "nan"}, {"w", "0"}});
    CHECK(r.last == 400 && has(b, "INVALID_ARGUMENT"), "non-finite drive argument rejected");
    r.post("/api/estop");
    CHECK(r.chassisV == 0 && r.chassisW == 0 && !r.chassisRotating, "e-stop callback stops chassis motion");
    b = r.post("/api/chassis/drive", {{"v", "0.1"}, {"w", "0"}});
    CHECK(r.last == 409 && has(b, "ESTOP_ACTIVE"), "drive refused while e-stop is latched");
    b = r.post("/api/chassis/rotate", {{"deg", "0"}, {"rate", "45"}});
    CHECK(r.last == 409 && has(b, "ESTOP_ACTIVE"), "rotation refused while e-stop is latched");
    r.post("/api/estop/reset");

    char buf[640];
    StatusSnapshot autoS; autoS.autoMode = true; autoS.autoRunKind = 1; autoS.blockColor = "RED"; autoS.showColorModal = true; autoS.autoSpot = 2; autoS.autoState = "SPOT_SETTLE";
    autoS.spotColors[0] = "GREEN"; autoS.spotColors[1] = "RED"; autoS.spotColors[2] = "BLUE";
    autoS.blockDistanceMm = 240.0f; autoS.ultrasonicMm = 310.0f;
    buildStatusJson(buf, sizeof(buf), autoS);
    CHECK(has(buf, "\"mode\":\"auto\"") && has(buf, "\"autoKind\":\"planb\"") && has(buf, "\"color\":\"RED\"") &&
          has(buf, "\"modal\":true") && has(buf, "\"spot\":2") && has(buf, "\"spots\":[\"GREEN\",\"RED\",\"BLUE\"]"),
          "auto status JSON includes modal color and 3-spot colors");

    r.web.onAutoStart([]() { return ApiResult{}; });
    r.web.onAutoPlanBStart([]() { return ApiResult{}; });
    b = r.post("/api/auto/start");
    CHECK(r.last == 200 && has(b, "\"ok\":true"), "auto start works when callback is installed");
    b = r.post("/api/auto/start", {{"mode", "planb"}});
    CHECK(r.last == 200 && has(b, "\"ok\":true"), "auto start mode=planb routes to Plan B callback");
    b = r.post("/api/auto/planb");
    CHECK(r.last == 200 && has(b, "\"ok\":true"), "auto planb alias route works");
    b = r.post("/api/auto/start", {{"mode", "bogus"}});
    CHECK(r.last == 400 && has(b, "INVALID_ARGUMENT"), "invalid auto mode rejected");
    r.web.onAutoStart(nullptr);
    r.web.onAutoPlanBStart(nullptr);
    b = r.post("/api/auto/start");
    CHECK(r.last == 501, "auto start falls back to 501 when unset");
    b = r.post("/api/auto/planb");
    CHECK(r.last == 501, "auto planb falls back to 501 when unset");
}

static void test_joint_endpoint()
{
    std::printf("[3] /api/arm/joint\n");
    Rig r;
    std::string b = r.post("/api/arm/joint", {{"sh", "30"}, {"el", "60"}}); CHECK(r.last == 200 && has(b, "\"ok\":true"), "accepted");
    std::string st = r.get("/api/status"); CHECK(std::fabs(numAfter(st, "\"tsh\":") - 30) < 0.01f && std::fabs(numAfter(st, "\"tel\":") - 60) < 0.01f, "targets set");
    r.settle(); st = r.get("/api/status");
    CHECK(std::fabs(numAfter(st, "\"sh\":") - 30) < 0.01f && std::fabs(numAfter(st, "\"el\":") - 60) < 0.01f && has(st, "\"moving\":false"), "arm arrived");
    // one joint only: the other must not change
    r.post("/api/arm/joint", {{"el", "90"}}); r.settle(); st = r.get("/api/status");
    CHECK(std::fabs(numAfter(st, "\"sh\":") - 30) < 0.01f && std::fabs(numAfter(st, "\"el\":") - 90) < 0.01f, "elbow-only command leaves the shoulder alone");
    r.post("/api/arm/joint", {{"sh", "10"}}); r.settle(); st = r.get("/api/status");
    CHECK(std::fabs(numAfter(st, "\"sh\":") - 10) < 0.01f && std::fabs(numAfter(st, "\"el\":") - 90) < 0.01f, "shoulder-only command leaves the elbow alone");
    // refusals
    b = r.post("/api/arm/joint", {{"sh", "200"}, {"el", "60"}}); dump("joint_limit", b);
    CHECK(r.last == 400 && has(b, "JOINT_LIMIT") && has(b, "\"allowed\":[-20.00,110.00]"), "shoulder above limit refused with allowed range: %s", b.c_str());
    b = r.post("/api/arm/joint", {{"sh", "30"}, {"el", "-5"}}); CHECK(r.last == 400 && has(b, "JOINT_LIMIT") && has(b, "[0.00,140.00]"), "elbow below limit refused");
    st = r.get("/api/status"); CHECK(std::fabs(numAfter(st, "\"tsh\":") - 10) < 0.01f, "a refused command changed nothing");
    b = r.post("/api/arm/joint", {{"sh", "abc"}}); CHECK(r.last == 400 && has(b, "INVALID_ARGUMENT"), "garbage refused");
    b = r.post("/api/arm/joint"); CHECK(r.last == 400 && has(b, "MISSING_ARGUMENT"), "no arguments refused");
    b = r.post("/api/arm/joint", {{"sh", "nan"}}); CHECK(r.last == 400, "nan refused");
}

static void test_cartesian_endpoints()
{
    std::printf("[4] /api/arm/vertical + /api/arm/horizontal\n");
    Rig r;
    r.post("/api/arm/joint", {{"sh", "50"}, {"el", "117"}}); r.settle();       // ~ (220,100)-ish pose
    std::string st = r.get("/api/status", {{"lim", "1"}});
    const float reach0 = numAfter(st, "\"reach\":"), h0 = numAfter(st, "\"height\":");
    const float hMax = numAfter(st, "\"h\":[", 1), hMin = numAfter(st, "\"h\":[", 0), rMax = numAfter(st, "\"r\":[", 1), rMin = numAfter(st, "\"r\":[", 0);
    std::printf("      pose (%.1f, %.1f)  height %.1f..%.1f  reach %.1f..%.1f\n", reach0, h0, hMin, hMax, rMin, rMax);

    std::string b = r.post("/api/arm/vertical", {{"z", std::to_string(h0 + 30)}}); CHECK(r.last == 200, "vertical in range accepted: %s", b.c_str());
    float maxDev = 0; r.run(20, [&]{ maxDev = std::max(maxDev, std::fabs(r.arm.reachMm() - reach0)); });
    CHECK(maxDev < 0.4f && std::fabs(r.arm.heightMm() - (h0 + 30)) < 0.4f, "vertical keeps the reach (drift %.3f) and arrives (%.2f)", maxDev, r.arm.heightMm());

    st = r.get("/api/status", {{"lim", "1"}});
    const float top = numAfter(st, "\"h\":[", 1);
    b = r.post("/api/arm/vertical", {{"z", std::to_string(top + 20)}}); dump("height_refused", b);
    CHECK(r.last == 400 && has(b, "HEIGHT_OUT_OF_RANGE") && has(b, "\"allowed\":["), "too high refused with the allowed range: %s", b.c_str());
    CHECK(std::fabs(numAfter(b, "\"allowed\":[", 1) - top) < 0.05f, "reported max equals the status limit (%.2f vs %.2f)", numAfter(b, "\"allowed\":[", 1), top);
    b = r.post("/api/arm/vertical", {{"z", std::to_string(top)}}); CHECK(r.last == 200, "exactly the reported limit is accepted");
    r.settle();

    b = r.post("/api/arm/horizontal", {{"x", "5000"}}); CHECK(r.last == 400 && has(b, "REACH_OUT_OF_RANGE") && has(b, "allowed"), "reach too far refused: %s", b.c_str());
    b = r.post("/api/arm/horizontal", {{"x", "-20"}}); CHECK(r.last == 400 && has(b, "REACH_OUT_OF_RANGE"), "behind the base refused");
    r.post("/api/arm/joint", {{"sh", "50"}, {"el", "117"}}); r.settle();
    const float h1 = r.arm.heightMm(), x1 = r.arm.reachMm(); float hdev = 0;
    b = r.post("/api/arm/horizontal", {{"x", std::to_string(x1 + 40)}}); CHECK(r.last == 200, "horizontal accepted: %s", b.c_str());
    r.run(20, [&]{ hdev = std::max(hdev, std::fabs(r.arm.heightMm() - h1)); });
    CHECK(hdev < 0.4f && std::fabs(r.arm.reachMm() - (x1 + 40)) < 0.4f, "horizontal keeps the height (drift %.3f)", hdev);
    b = r.post("/api/arm/vertical"); CHECK(r.last == 400 && has(b, "MISSING_ARGUMENT"), "missing z");

    Rig u(false);
    b = u.post("/api/arm/vertical", {{"z", "100"}}); CHECK(u.last == 409 && has(b, "GEOMETRY_NOT_CONFIGURED"), "unconfirmed geometry -> 409");
    b = u.post("/api/arm/preset", {{"i", "0"}});     CHECK(u.last == 409 && has(b, "GEOMETRY_NOT_CONFIGURED"), "preset with unconfirmed geometry -> 409");
    st = u.get("/api/status", {{"lim", "1"}});       CHECK(has(st, "\"geom\":false") && !has(st, "\"lim\""), "no limits without geometry, geom:false");
    b = u.post("/api/arm/joint", {{"sh", "20"}, {"el", "60"}}); CHECK(u.last == 200, "angle moves still work without geometry");
}

static void test_base_and_presets()
{
    std::printf("[5] /api/arm/base (safe rotation) + /api/arm/preset\n");
    Rig r;
    std::string b = r.post("/api/arm/base", {{"deg", "45"}}); CHECK(r.last == 200, "accepted");
    std::string st = r.get("/api/status"); CHECK(has(st, "\"pend\":true") && std::fabs(numAfter(st, "\"base\":")) < 0.01f, "arm moves to rotatePos first, base still at 0");
    bool baseMovedEarly = false, sawRot = false;
    r.run(30, [&]{ if (std::fabs(r.arm.jointAngle(ArmJoint::BASE)) > 1e-6f && !(std::fabs(r.arm.jointAngle(ArmJoint::SHOULDER) - r.cfg.rotateAngles.shoulderDeg) < 0.01f)) baseMovedEarly = true;
                   if (r.arm.isRotating()) { sawRot = true; } });
    CHECK(!baseMovedEarly && sawRot, "base never moved before the arm reached rotatePos");
    st = r.get("/api/status"); CHECK(std::fabs(numAfter(st, "\"base\":") - 45) < 0.01f && has(st, "\"rot\":false") && has(st, "\"pend\":false"), "base reached 45, flags cleared");
    // mid-rotation: arm commands refused with 409
    r.post("/api/arm/base", {{"deg", "-60"}}); r.run(1.0);
    st = r.get("/api/status"); CHECK(has(st, "\"rot\":true"), "status shows the base turning");
    b = r.post("/api/arm/joint", {{"sh", "20"}, {"el", "60"}}); dump("base_rotating", b);
    CHECK(r.last == 409 && has(b, "BASE_ROTATING"), "shoulder/elbow refused while the base turns: %s", b.c_str());
    b = r.post("/api/arm/preset", {{"i", "1"}}); CHECK(r.last == 409 && has(b, "BASE_ROTATING"), "preset refused while the base turns");
    r.settle();
    b = r.post("/api/arm/base", {{"deg", "120"}}); CHECK(r.last == 400 && has(b, "JOINT_LIMIT") && has(b, "[-90.00,90.00]"), "base outside its limits refused: %s", b.c_str());

    // presets
    b = r.post("/api/arm/preset", {{"i", "0"}}); CHECK(r.last == 200, "preset 0 accepted: %s", b.c_str());
    r.settle();
    const auto& p = r.cfg.presets[0];
    CHECK(std::fabs(r.arm.reachMm() - p.reachMm) < 0.3f && std::fabs(r.arm.heightMm() - p.heightMm) < 0.3f, "preset 0 reached (%.1f, %.1f)", r.arm.reachMm(), r.arm.heightMm());
    for (const char* bad : { "9", "-1", "99" }) { b = r.post("/api/arm/preset", {{"i", bad}}); CHECK(r.last == 400 && has(b, "BAD_INDEX"), "preset %s -> BAD_INDEX", bad); }
    b = r.post("/api/arm/preset", {{"i", "1.5"}}); CHECK(r.last == 400 && has(b, "INVALID_ARGUMENT"), "fractional index refused");
    b = r.post("/api/arm/preset", {{"i", "x"}});   CHECK(r.last == 400 && has(b, "INVALID_ARGUMENT"), "non-number index refused");
}

static void test_estop_and_gripper()
{
    std::printf("[6] e-stop latch + gripper\n");
    Rig r;
    std::string b = r.post("/api/gripper/width", {{"mm", "70"}}); CHECK(r.last == 200 && has(b, "\"target\":70.0"), "gripper command works: %s", b.c_str());
    r.post("/api/arm/joint", {{"sh", "20"}, {"el", "60"}}); r.run(0.5);
    CHECK(r.arm.isMoving(), "arm is moving");
    b = r.post("/api/estop"); CHECK(r.last == 200, "e-stop accepted");
    const float sh = r.arm.jointAngle(ArmJoint::SHOULDER);
    r.run(2.0); CHECK(!r.arm.isMoving() && std::fabs(r.arm.jointAngle(ArmJoint::SHOULDER) - sh) < 1e-4f, "arm holds position after e-stop");
    std::string st = r.get("/api/status"); CHECK(has(st, "\"mode\":\"estop\""), "status reports estop");
    for (auto u : { "/api/arm/joint", "/api/arm/base", "/api/arm/vertical", "/api/arm/horizontal", "/api/arm/preset", "/api/gripper/width" })
    {
        Args a = {{"sh", "10"}, {"deg", "10"}, {"z", "100"}, {"x", "200"}, {"i", "0"}, {"mm", "50"}};
        b = r.post(u, a); CHECK(r.last == 409 && has(b, "ESTOP_ACTIVE"), "%s refused while latched", u);
    }
    r.get("/api/status"); CHECK(r.last == 200, "status still readable during e-stop");
    r.post("/api/estop/reset"); st = r.get("/api/status");
    CHECK(has(st, "\"mode\":\"manual\"") && !r.arm.isMoving(), "reset clears the latch and does NOT resume motion");
    b = r.post("/api/arm/joint", {{"sh", "30"}, {"el", "60"}}); CHECK(r.last == 200, "commands work again after reset");
}

int main()
{
    test_parse_and_json();
    test_page_status_basics();
    test_chassis_endpoints();
    test_joint_endpoint();
    test_cartesian_endpoints();
    test_base_and_presets();
    test_estop_and_gripper();
    std::printf("\n%d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
