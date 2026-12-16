// ARM SERIAL CALIBRATION CONSOLE.   Build/upload:  pio run -e arm_serial -t upload   then  pio device monitor -b 115200 --echo
// Type 'help'. Use it with the horns OFF first. No Wi-Fi, no web page.
//   joint commands (j, se, stow) go through ArmControl: limits, speed ramp, soft start.
//   raw commands   (v, p)        go straight to the servo driver: ArmControl no longer knows the pose -> press EN afterwards.
#include <Arduino.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include "arm_params.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/arm_control.hpp"

namespace
{
    const ArmParams::ArmConfig cfg = ArmParams::defaultConfig();
    ServoMotorDriver servoB(makeArmServoConfig(cfg.joints[0]));
    ServoMotorDriver servoS(makeArmServoConfig(cfg.joints[1]));
    ServoMotorDriver servoE(makeArmServoConfig(cfg.joints[2]));
    ArmControl       arm(servoB, servoS, servoE, cfg);

    ServoMotorDriver* const SV[3]   = { &servoB, &servoS, &servoE };
    const ArmJoint          JT[3]   = { ArmJoint::BASE, ArmJoint::SHOULDER, ArmJoint::ELBOW };
    const char* const       NAME[3] = { "base", "shoulder", "elbow" };
    bool ready = false;
    char line[96]; size_t len = 0;

    int jointIndex(const char* t) { if (!t) return -1; switch (t[0]) { case 'b': return 0; case 's': return 1; case 'e': return 2; default: return -1; } }
    const char* statusName(ArmStatus s)
    {
        switch (s) { case ArmStatus::OK: return "OK"; case ArmStatus::NOT_INITIALIZED: return "NOT_INITIALIZED";
                     case ArmStatus::BASE_ROTATING: return "BASE_ROTATING (arm locked while the base turns)"; default: return "REFUSED"; }
    }

    void help()
    {
        Serial.println(F("\nArm serial console   (joint letters: b = base, s = shoulder, e = elbow)"));
        Serial.println(F("  s                 status: joint angle, servo angle, pulse, limits"));
        Serial.println(F("  j <b|s|e> <deg>   move ONE joint to a JOINT angle (limits + speed ramp; the base first parks the arm in the rotate pose)"));
        Serial.println(F("  se <sh> <el>      move shoulder and elbow together (joint angles)"));
        Serial.println(F("  stow | x          go to stow | stop everything where it is"));
        Serial.println(F("  v <b|s|e> <deg>   RAW servo angle, SIGNED (-90..+90, 0 = centre), clamped to the joint's servo window, no ramp"));
        Serial.println(F("  p <b|s|e> <us>    RAW pulse in us (clamped to the pulse range only: can hit an end stop! horn OFF)"));
        Serial.println(F("  off | on          servos limp | resume       (limp arm drops under gravity)"));
        Serial.println(F("  z <b|s|e> <commanded> <measured>   suggests a new servoZeroDeg from a measured joint angle"));
        Serial.println(F("After v / p press EN before using j / se / stow again.\n"));
    }

    void status()
    {
        Serial.println(F("joint      angle(target)    servo     pulse   joint limits   zero  dir  ratio"));
        for (int i = 0; i < 3; ++i)
        {
            const auto& j = cfg.joints[i];
            Serial.printf("%-9s %7.1f(%6.1f)  %7.1f  %6u us  %6.1f..%-6.1f %6.1f  %+d  %.1f\n", NAME[i],
                          arm.jointAngle(JT[i]), arm.targetAngle(JT[i]), SV[i]->getAngle(), (unsigned)SV[i]->getPulseUs(),
                          j.minDeg, j.maxDeg, j.servoZeroDeg, (int)j.direction, j.gearRatio);
        }
        Serial.printf("moving=%d  boot move done=%d\n", (int)arm.isMoving(), (int)arm.bootMoveDone());
    }

    void handle(char* l)
    {
        char* tok[4] = { nullptr, nullptr, nullptr, nullptr }; int n = 0;
        for (char* t = strtok(l, " \t\r\n"); t && n < 4; t = strtok(nullptr, " \t\r\n")) tok[n++] = t;
        if (n == 0) return;
        const char* c = tok[0];
        if (!strcmp(c, "help") || !strcmp(c, "h") || !strcmp(c, "?")) { help(); return; }
        if (!strcmp(c, "s"))    { status(); return; }
        if (!strcmp(c, "x"))    { arm.stop();    Serial.println(F("stopped")); return; }
        if (!strcmp(c, "off"))  { arm.disable(); Serial.println(F("servos limp")); return; }
        if (!strcmp(c, "on"))   { arm.enable();  Serial.println(F("servos holding")); return; }
        if (!strcmp(c, "stow")) { Serial.printf("stow: %s\n", statusName(arm.stow())); return; }
        if (!strcmp(c, "se") && n >= 3)
        {
            Serial.printf("se: %s  (angles outside the limits are clamped)\n", statusName(arm.moveShoulderElbowTo(atof(tok[1]), atof(tok[2]))));
            return;
        }
        const int i = jointIndex(n >= 2 ? tok[1] : nullptr);
        if (!strcmp(c, "j") && i >= 0 && n >= 3)
        {
            Serial.printf("j %s %.1f: %s  (limits %.1f..%.1f)\n", NAME[i], atof(tok[2]), statusName(arm.moveJointTo(JT[i], atof(tok[2]))), cfg.joints[i].minDeg, cfg.joints[i].maxDeg);
            return;
        }
        if (!strcmp(c, "v") && i >= 0 && n >= 3)
        {
            SV[i]->setAngle(atof(tok[2]));
            Serial.printf("v %s: servo %.1f deg, pulse %u us (window %.1f..%.1f). Press EN before j/se/stow.\n", NAME[i], SV[i]->getAngle(), (unsigned)SV[i]->getPulseUs(), SV[i]->minLimitDeg(), SV[i]->maxLimitDeg());
            return;
        }
        if (!strcmp(c, "p") && i >= 0 && n >= 3)
        {
            SV[i]->setPulseUs((uint16_t)atoi(tok[2]));
            Serial.printf("p %s: pulse %u us. Press EN before j/se/stow.\n", NAME[i], (unsigned)SV[i]->getPulseUs());
            return;
        }
        if (!strcmp(c, "z") && i >= 0 && n >= 4)
        {
            const auto& j = cfg.joints[i];
            const float cmd = atof(tok[2]), meas = atof(tok[3]);
            Serial.printf("z %s: servoZeroDeg %.1f -> %.1f   (new = old + direction x ratio x (commanded - measured))\n", NAME[i], j.servoZeroDeg, j.servoZeroDeg + j.direction * j.gearRatio * (cmd - meas));
            return;
        }
        Serial.println(F("?  type 'help'"));
    }
}

void setup()
{
    Serial.begin(115200);
    delay(800);
    Serial.println(F("\nArm serial console"));
#ifdef ARM_BENCH_PROFILE
    Serial.println(F("PROFILE: BENCH - every joint limited to +-30 servo deg around centre"));
#else
    Serial.println(F("PROFILE: FULL"));
#endif
    if (!arm.init())
    {
        if (arm.configError()) Serial.printf("CONFIG ERROR - no pulse sent: %s\n", arm.configError());
        else                   Serial.println(F("ERROR: servo driver failed to initialise"));
        return;
    }
    while (!arm.bootPulsesSent()) { arm.update(millis()); delay(5); }   // staggered first pulses at the assumed boot pose
    ready = true;
    help();
    status();
}

void loop()
{
    if (!ready) return;
    arm.update(millis());
    while (Serial.available())
    {
        const char ch = (char)Serial.read();
        if (ch == '\n' || ch == '\r') { if (len) { line[len] = 0; handle(line); len = 0; } }
        else if (len < sizeof(line) - 1) line[len++] = ch;
    }
}
