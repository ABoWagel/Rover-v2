// IMU SERIAL CONSOLE.   Build/upload:  pio run -e imu_serial -t upload   then  pio device monitor -b 115200 --echo
// Type 'help'. Keep the robot STILL while it boots (the gyro is calibrated at start-up).
#include <Arduino.h>
#include <cstdlib>
#include <cstring>
#include "drivers/imu/imu_driver.hpp"

namespace
{
    ImuDriver imu;
    bool     ready = false;
    bool     jsonMode = false;
    uint32_t streamEveryMs = 200;
    uint32_t lastPrintMs = 0;
    char     line[64]; size_t len = 0;

    void help()
    {
        Serial.println(F("\nIMU serial console"));
        Serial.println(F("  p              print one reading"));
        Serial.println(F("  s <ms>         stream every <ms> (0 = stop)"));
        Serial.println(F("  json           toggle JSON / readable text"));
        Serial.println(F("  ch             list the channels (feedbacks) and which are ON"));
        Serial.println(F("  ch <name>      toggle one: accel gyro temp orient quat linear yaw motion"));
        Serial.println(F("  z              zero yaw: the current heading becomes 0"));
        Serial.println(F("  m              mark heading, then rotate the robot: 'turned' shows the degrees since the mark"));
        Serial.println(F("  c              recalibrate the gyro (robot must be still, ~2 s)"));
        Serial.println(F("  st             driver status\n"));
    }

    void printText(const ImuData& d)
    {
        if (d.has(IMU_ORIENTATION))  Serial.printf("yaw %7.2f  roll %6.2f  pitch %6.2f  rate %6.1f | ", d.yawDeg, d.rollDeg, d.pitchDeg, d.yawRateDps);
        if (d.has(IMU_YAW_TRACKING)) Serial.printf("total %8.2f  turned %8.2f | ", d.yawContinuousDeg, d.yawFromMarkDeg);
        if (d.has(IMU_GYRO))         Serial.printf("gyro %6.1f %6.1f %6.1f | ", d.gyro.x, d.gyro.y, d.gyro.z);
        if (d.has(IMU_ACCEL))        Serial.printf("acc %5.2f %5.2f %5.2f | ", d.accel.x, d.accel.y, d.accel.z);
        if (d.has(IMU_LINEAR_ACCEL)) Serial.printf("lin %5.2f %5.2f %5.2f | ", d.linearAccel.x, d.linearAccel.y, d.linearAccel.z);
        if (d.has(IMU_QUATERNION))   Serial.printf("q %.3f %.3f %.3f %.3f | ", d.q.w, d.q.x, d.q.y, d.q.z);
        if (d.has(IMU_TEMPERATURE))  Serial.printf("%.1fC | ", d.temperatureC);
        if (d.has(IMU_MOTION))       Serial.printf("%s tilt %.1f", d.stationary ? "STILL" : "moving", d.tiltDeg);
        Serial.println();
    }

    void printReading()
    {
        const ImuData& d = imu.data();
        if (d.available == 0) { Serial.println(F("no data yet")); return; }
        if (jsonMode) { char buf[512]; if (imuToJson(buf, sizeof(buf), d) > 0) Serial.println(buf); }
        else printText(d);
    }

    void listChannels()
    {
        for (const auto& e : IMU_CHANNEL_NAMES)
            Serial.printf("  %-7s %s\n", e.name, (imu.channels() & e.channel) ? "ON" : "off");
    }

    void status()
    {
        const ImuStatus s = imu.status();
        Serial.printf("chip 0x%02X  healthy=%d  gyroCalibrated=%d  errors=%lu  lastSample=%lu ms ago\n",
                      s.chipId, (int)s.healthy, (int)s.gyroCalibrated, (unsigned long)s.errorCount, (unsigned long)s.sampleAgeMs);
        Serial.printf("gyro bias: %.3f %.3f %.3f deg/s   driver says: %s\n", s.gyroBiasDps.x, s.gyroBiasDps.y, s.gyroBiasDps.z, imu.lastError());
    }

    void handle(char* cmd)
    {
        char* tok = strtok(cmd, " ");
        if (!tok) return;
        char* arg = strtok(nullptr, " ");

        if (!strcmp(tok, "help"))       help();
        else if (!strcmp(tok, "p"))     printReading();
        else if (!strcmp(tok, "s"))     { streamEveryMs = arg ? (uint32_t)atoi(arg) : 200; Serial.printf("stream every %lu ms\n", (unsigned long)streamEveryMs); }
        else if (!strcmp(tok, "json"))  { jsonMode = !jsonMode; Serial.println(jsonMode ? F("JSON") : F("text")); }
        else if (!strcmp(tok, "ch"))
        {
            if (!arg) { listChannels(); return; }
            const uint32_t c = imuChannelFromName(arg);
            if (c == IMU_NONE) { Serial.println(F("unknown channel")); return; }
            if (imu.channels() & c) imu.disableChannels(c); else imu.enableChannels(c);
            listChannels();
        }
        else if (!strcmp(tok, "z"))     { imu.zeroYaw(); Serial.println(F("yaw zeroed")); }
        else if (!strcmp(tok, "m"))     { imu.markYaw(); Serial.println(F("marked: rotate the robot now, watch 'turned'")); }
        else if (!strcmp(tok, "c"))     { Serial.println(imu.recalibrateGyro() ? F("gyro calibrated") : F("calibration rejected: the robot moved")); }
        else if (!strcmp(tok, "st"))    status();
        else Serial.println(F("unknown command, type 'help'"));
    }
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println(F("\nIMU bench. Keep the robot still: calibrating the gyro..."));
    ready = imu.init();
    if (!ready) { Serial.printf("IMU init FAILED: %s\n", imu.lastError()); return; }
    Serial.printf("IMU ready. %s\n", imu.lastError());
    help();
}

void loop()
{
    if (!ready) { delay(1000); return; }

    imu.update();

    if (streamEveryMs && millis() - lastPrintMs >= streamEveryMs) { lastPrintMs = millis(); printReading(); }

    while (Serial.available())
    {
        const char c = (char)Serial.read();
        if (c == '\n' || c == '\r') { if (len) { line[len] = 0; handle(line); len = 0; } }
        else if (len < sizeof(line) - 1) line[len++] = c;
    }
}
