#pragma once

#include <Arduino.h>

enum AlertLevel {
    L_DEBUG, // grey
    L_INFO,  // white
    L_PASS,  // green
    L_WARN,  // yellow
    L_FAIL,  // red
    L_ERROR, // red, bold
    L_FATAL, // idk
    L_STATE
};

struct ImuData {
    // Signed MPU6050 counts in sensor axes (identical in real and HIL modes).
    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;
};

// Application stages. Only the main sketch chooses when these change.
// Numeric values are also reported as telemetry; keep the paired wire mapping.
enum class FlightStage : uint32_t { 
    Booting = 0, 
    WaitingForStart = 1, 
    InFlight = 2, 
    Complete = 3, 
    Aborted = 4 };

struct Sensors {
    bool allOk = false;
    bool statusAccel = false;
    bool statusGyro = false;
};

struct Settings {
    bool HIL_mode = true; // Change to false, rebuild and upload for real I2C sensors.
    bool testMode = false;
    bool showTimestamps = false;
    AlertLevel minLevel = L_DEBUG; // all messages show
    bool useSerialColors = true;
};

struct EventList {
    bool preFlight = true;
    bool ready = false;
    bool abort = false;
};

struct Timestamps {
    unsigned long bootTime = 0;
    unsigned long setupCompleteTime = 0;
    unsigned long setupDuration = 0;
    unsigned long launchTime = 0;
    unsigned long completeTime = 0;
};

struct Pins {
    uint8_t testRead = 5;
};
