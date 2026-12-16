// Four-wheel drivetrain bench for the two MDD10A outputs.
// Build/upload: pio run -e motor_web -t upload
// The front/rear motors on each side run together and cannot be tested independently here.
// Configure Pins::LEFT_SIDE and Pins::RIGHT_SIDE as the MDD10A channel pin maps first.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "pin_definitions.hpp"
#include "wifi_secrets.hpp"
#include "drivers/dc_motor/dc_motor_driver.hpp"

namespace
{
    constexpr float MAX_TEST_DUTY_PERCENT = 25.0f;
    constexpr uint32_t COMMAND_TIMEOUT_MS = 400;
    constexpr uint8_t UNUSED_DIR_PIN = 255;

    const Pins::MotorPins& leftPins = Pins::LEFT_SIDE;
    const Pins::MotorPins& rightPins = Pins::RIGHT_SIDE;

    MotorDriver leftMotor(leftPins.pwm, leftPins.dirA, leftPins.dirB, leftPins.encA, leftPins.encB);
    MotorDriver rightMotor(rightPins.pwm, rightPins.dirA, rightPins.dirB, rightPins.encA, rightPins.encB);
    WebServer server(80);

    bool motorsReady = false;
    bool commandActive = false;
    float leftDuty = 0.0f;
    float rightDuty = 0.0f;
    uint32_t lastCommandMs = 0;

    const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Rover Motor Bench</title>
<style>
:root{color-scheme:dark;--bg:#0b1019;--panel:#151e2b;--line:#344258;--text:#f4f7fc;--muted:#aab6c9;--green:#1fd6a9;--red:#ff5668;--amber:#ffc15a}
*{box-sizing:border-box}body{margin:0;padding:20px;background:var(--bg);color:var(--text);font:16px system-ui,sans-serif}
main{max-width:900px;margin:auto}h1{font-size:clamp(24px,5vw,36px);margin:0 0 8px}p{color:var(--muted);line-height:1.45}
.warning{border:1px solid var(--amber);border-radius:10px;padding:12px;color:var(--amber);margin:16px 0}
.state{padding:10px;border-radius:8px;background:var(--panel);margin:14px 0}.state.bad{color:var(--red)}.state.good{color:var(--green)}
.duty{display:flex;align-items:center;gap:14px;background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:14px}
input{width:100%;accent-color:var(--green)}#pct{font-variant-numeric:tabular-nums;min-width:4em;text-align:right}
.sides{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:14px;margin:16px 0}
section{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:16px}
h2{margin:0 0 4px}small{color:var(--muted)}
.controls{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin:16px 0}
button{min-height:64px;border:1px solid var(--line);border-radius:10px;background:#202c3c;color:var(--text);font:700 16px system-ui;touch-action:none;user-select:none}
button:active{background:#2b3c52}button:disabled{opacity:.4}
#stop{width:100%;min-height:56px;background:#451721;border-color:var(--red);margin:4px 0 16px}
.telemetry{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.metric{background:#0d141e;padding:12px;border-radius:8px}.metric b{display:block;font-size:20px;font-variant-numeric:tabular-nums}
.footer{font-size:13px;color:var(--muted)}
</style>
</head>
<body><main>
<h1>Four-motor bench</h1>
<p>Test the left and right MDD10A outputs at low duty. Each side's front and rear motors are wired together, so both motors on that side run at the same time and cannot be isolated by this page. The + and - buttons test electrical direction; check which direction actually moves the rover forward.</p>
<div class="warning">Raise and secure the rover so all wheels are clear. Confirm the paired motors' combined stall/start current is within the MDD10A channel rating. Keep a physical power disconnect within reach. Start at low duty. This is not a substitute for an emergency stop.</div>
<div id="state" class="state">Checking bench configuration…</div>
<label class="duty">Test duty
<input id="duty" type="range" min="5" max="25" step="1" value="10">
<b id="pct">10%</b></label>
<div class="sides">
<section><h2>Left pair</h2><small>Front-left + rear-left; encoder on configured left channel</small>
<div class="controls"><button data-side="left" data-dir="1">Hold + output</button><button data-side="left" data-dir="-1">Hold - output</button></div>
<div class="telemetry"><div class="metric">Encoder ticks<b id="lt">—</b></div><div class="metric">Ticks/sec<b id="lv">—</b></div></div></section>
<section><h2>Right pair</h2><small>Front-right + rear-right; encoder on configured right channel</small>
<div class="controls"><button data-side="right" data-dir="1">Hold + output</button><button data-side="right" data-dir="-1">Hold - output</button></div>
<div class="telemetry"><div class="metric">Encoder ticks<b id="rt">—</b></div><div class="metric">Ticks/sec<b id="rv">—</b></div></div></section>
</div>
<button id="stop" type="button">STOP BOTH SIDES</button>
<p class="footer">The page refreshes its status while open. If command refresh stops, firmware brakes both outputs after 400 ms. It also brakes on reset or disconnection.</p>
</main>
<script>
const $=s=>document.querySelector(s),active={left:0,right:0};let ready=false,stream=null,last={lt:0,rt:0,t:performance.now()};
$('#duty').oninput=()=>$('#pct').textContent=$('#duty').value+'%';
function fail(message){ready=false;active.left=active.right=0;$('#state').className='state bad';$('#state').textContent=message;document.querySelectorAll('[data-side]').forEach(b=>b.disabled=true);clearInterval(stream);stream=null}
async function postDrive(){if(!ready)return;const d=+$('#duty').value;try{const r=await fetch('/api/drive?left='+(active.left*d)+'&right='+(active.right*d),{method:'POST'});if(!r.ok)throw Error('drive rejected: '+r.status)}catch(e){fail('Command link failed. Firmware watchdog will stop both sides.')}}
function startStream(){if(!stream){postDrive();stream=setInterval(postDrive,100)}}
function release(side){active[side]=0;if(!active.left&&!active.right){clearInterval(stream);stream=null}postDrive()}
document.querySelectorAll('[data-side]').forEach(b=>{
 const side=b.dataset.side,dir=+b.dataset.dir;
 b.addEventListener('pointerdown',e=>{if(!ready)return;e.preventDefault();b.setPointerCapture(e.pointerId);active[side]=dir;startStream()});
 ['pointerup','pointercancel','lostpointercapture'].forEach(k=>b.addEventListener(k,()=>{if(active[side]===dir)release(side)}));
 b.addEventListener('contextmenu',e=>e.preventDefault());
});
$('#stop').onclick=async()=>{active.left=active.right=0;clearInterval(stream);stream=null;try{await fetch('/api/stop',{method:'POST'})}catch(e){fail('Stop request failed. Firmware watchdog will stop both sides.')}}
async function poll(){try{const r=await fetch('/api/status',{cache:'no-store'});if(!r.ok)throw Error('status '+r.status);const s=await r.json();ready=!!s.ready;
 $('#state').className='state '+(ready?'good':'bad');$('#state').textContent=ready?'Ready — hold a direction button to run its side pair.':s.message;
 document.querySelectorAll('[data-side]').forEach(b=>b.disabled=!ready);
 if(!ready){active.left=active.right=0;clearInterval(stream);stream=null}
 if(s.ready){$('#lt').textContent=s.leftTicks;$('#rt').textContent=s.rightTicks;const now=performance.now(),dt=(now-last.t)/1000;if(dt>0){$('#lv').textContent=((s.leftTicks-last.lt)/dt).toFixed(0);$('#rv').textContent=((s.rightTicks-last.rt)/dt).toFixed(0)}last={lt:s.leftTicks,rt:s.rightTicks,t:now}}
 }catch(e){fail('Status link lost. Firmware watchdog will stop both sides.')}finally{setTimeout(poll,250)}}
poll();
</script></body></html>
)HTML";

    bool pinMapValid(const Pins::MotorPins& pins)
    {
        if (pins.pwm >= 34 || pins.dirA >= 34 || pins.encA >= 40 || pins.encB >= 40 ||
            pins.encA == pins.encB || pins.pwm == pins.dirA ||
            pins.pwm == pins.encA || pins.pwm == pins.encB ||
            pins.dirA == pins.encA || pins.dirA == pins.encB)
            return false;
        if (pins.dirB != UNUSED_DIR_PIN &&
            (pins.dirB >= 34 || pins.dirB == pins.pwm || pins.dirB == pins.dirA ||
             pins.dirB == pins.encA || pins.dirB == pins.encB))
            return false;
        return true;
    }

    bool sidePinsDistinct()
    {
        const uint8_t left[] = {leftPins.pwm, leftPins.dirA, leftPins.encA, leftPins.encB, leftPins.dirB};
        const uint8_t right[] = {rightPins.pwm, rightPins.dirA, rightPins.encA, rightPins.encB, rightPins.dirB};
        for (uint8_t l : left)
            for (uint8_t r : right)
                if (l != UNUSED_DIR_PIN && l == r) return false;
        return true;
    }

    bool readDuty(const char* name, float& value)
    {
        if (!server.hasArg(name)) return false;
        const String text = server.arg(name);
        char* end = nullptr;
        value = std::strtof(text.c_str(), &end);
        return end != text.c_str() && *end == '\0' && std::isfinite(value);
    }

    void stopMotors()
    {
        if (motorsReady)
        {
            leftMotor.brake();
            rightMotor.brake();
        }
        leftDuty = rightDuty = 0.0f;
        commandActive = false;
    }

    void sendStatus()
    {
        char json[192];
        if (!motorsReady)
        {
            std::snprintf(json, sizeof(json),
                          "{\"ready\":false,\"message\":\"Motor pins are not configured or are invalid; outputs remain disabled.\"}");
        }
        else
        {
            std::snprintf(json, sizeof(json),
                          "{\"ready\":true,\"leftTicks\":%ld,\"rightTicks\":%ld}",
                          static_cast<long>(leftMotor.getTicks()), static_cast<long>(rightMotor.getTicks()));
        }
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "application/json", json);
    }

    void handleDrive()
    {
        if (!motorsReady) { server.send(503, "application/json", "{\"error\":\"MOTOR_PINS_NOT_CONFIGURED\"}"); return; }
        float left = 0.0f, right = 0.0f;
        if (!readDuty("left", left) || !readDuty("right", right))
        {
            server.send(400, "application/json", "{\"error\":\"INVALID_DUTY\"}");
            return;
        }
        if (std::fabs(left) > MAX_TEST_DUTY_PERCENT || std::fabs(right) > MAX_TEST_DUTY_PERCENT)
        {
            server.send(400, "application/json", "{\"error\":\"DUTY_LIMIT\",\"max\":25}");
            return;
        }
        leftDuty = left;
        rightDuty = right;
        leftMotor.setDutyCycle(leftDuty);
        rightMotor.setDutyCycle(rightDuty);
        commandActive = left != 0.0f || right != 0.0f;
        lastCommandMs = millis();
        server.send(200, "application/json", "{\"ok\":true}");
    }

    void configureRoutes()
    {
        server.on("/", HTTP_GET, []() { server.send_P(200, "text/html; charset=utf-8", PAGE); });
        server.on("/api/status", HTTP_GET, []() { sendStatus(); });
        server.on("/api/drive", HTTP_POST, []() { handleDrive(); });
        server.on("/api/stop", HTTP_POST, []() {
            stopMotors();
            server.send(200, "application/json", "{\"ok\":true}");
        });
        server.onNotFound([]() { server.send(404, "application/json", "{\"error\":\"NOT_FOUND\"}"); });
    }
}

void setup()
{
    Serial.begin(115200);
    delay(300);
    Serial.println(F("\nFour-motor paired-output web bench"));

    const bool pinsValid = pinMapValid(leftPins) && pinMapValid(rightPins) && sidePinsDistinct();
    if (Pins::CHASSIS_PINS_CONFIGURED && pinsValid)
    {
        leftMotor.init();
        rightMotor.init();
        motorsReady = true;
        Serial.println(F("MDD10A side outputs initialized; front/rear motors run as pairs."));
    }
    else
    {
        Serial.println(F("Motor outputs DISABLED. Configure LEFT_SIDE/RIGHT_SIDE pins and set CHASSIS_PINS_CONFIGURED=true."));
    }

    configureRoutes();
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD))
    {
        Serial.println(F("ERROR: could not start the access point."));
        stopMotors();
        return;
    }
    Serial.printf("Join Wi-Fi \"%s\", then open http://192.168.4.1\n", WIFI_AP_SSID);
    server.begin();
}

void loop()
{
    server.handleClient();
    if (commandActive && millis() - lastCommandMs > COMMAND_TIMEOUT_MS)
        stopMotors();
}
