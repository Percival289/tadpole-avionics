// Tadpole application entry point.
// setup() owns boot; loop() owns input handling, flight stages and engine timing.
// Device/board interfaces keep hardware and HIL transport out of this file.
#include "src/core/state.h"
#include "src/core/logger.h"
#include "src/control/engine.h"
#include "src/devices/imu/lf_mpu6050.h"
#include "src/platform/board.h"
#include <cstdio>

const float CODE_VERSION = 0.3f; // For verification when doing sensitive changes

MPU6050 imu1(0x68);
ImuData primaryImu{};



// DEV: 15s burn duration hard-coded for now
constexpr uint32_t BURN_DURATION_MS = 15000;


// DEV: Temporary hard set throttle values for testing
constexpr float BURN_THROTTLE = 0.90f; // Throttle fraction: 0.0 is off, 1.0 is full.


// Set to boot by default
FlightStage flightStage = FlightStage::Booting;

uint32_t burnStartMs = 0;
uint32_t burnElapsedMs = 0;
float requestedThrottle = 0;

bool checkSensor(const char* name, bool status, const char* src = "BOOT3");


// Logic for when flight stages switch. Runs once on stage switch and then 
// in the loop() function the rest loops every tick.

// PID and continuous logic should NOT be here. This is for things like opening valves and firing the igniter.
void enterFlightStage(FlightStage next) {

    // Return if we try to switch to the current stage, this is what makes it run only once.
    if (next == flightStage)
        return;
    flightStage = next;
    events.preFlight = next == FlightStage::Booting || next == FlightStage::WaitingForStart;
    events.ready = next == FlightStage::WaitingForStart;

    switch (next) {

    case FlightStage::Booting:

        logMessage(L_STATE, "BOOT", "BOOTING");
        break;

    case FlightStage::WaitingForStart:

        logMessage(L_STATE, "PREFLIGHT", "READY FOR FLIGHT!!!");
        break;

    case FlightStage::InFlight: {
        // Entering flight stage.

        // TODO: Open valves and start engine, etc.

        logMessage(L_STATE, "FLIGHT", "ENGINE IGNITION");
        break;

    }

    case FlightStage::Complete:

        // TODO: Shutdown procedure goes here. Close valves etc.

        logMessage(L_STATE, "COMPLETE", "All systems safed");
        break;

    case FlightStage::Aborted:

        logMessage(L_FATAL, "ABORT", "FLIGHT ABORTED - engine OFF");
        break;

    }
}

// All abort conditions set events.abort. This is the one place that applies it.
// Called during boot and every loop so the engine stays commanded off.
[[nodiscard]] bool handleAbort() {

    if (!events.abort) {
        return false;
    }

    // Cut throttle
    // TODO: Close
    requestedThrottle = 0;
    enterFlightStage(FlightStage::Aborted); // Entry actions and message run once.

    board::reportFlightStatus(flightStage, burnElapsedMs);
    engine::setThrottle(requestedThrottle);

    return true;
}

void setup() {

    // -----------------------------------------------------
    //
    // BOOT 1: Initialize board, serial, pins, and memory
    //
    // -----------------------------------------------------

    board::begin();


    // DEV these need to be changed
    requestedThrottle = 0;
    board::reportFlightStatus(flightStage, burnElapsedMs);
    engine::setThrottle(requestedThrottle);


    Serial.begin(115200); // Begin serial monitor
    timestamps.bootTime = millis(); // Start of boot time


    // TODO: Serial display init, will change to transmit over radio link
    // What can be moved to board::begin()? preferably pin setups
    pinMode(pins.testRead, INPUT_PULLUP);
    delay(10);
    
    // Show TADPOLE boot text in console with version
    showBootText(CODE_VERSION);



    // TODO: These are placeholders for EEPROM boot
    logMessage(L_INFO, "BOOT1", "Checking for hot restart conditions");
    logMessage(L_WARN, "BOOT1", "SD card not available");
    logMessage(L_INFO, "BOOT1", "Reading EEPROM...");
    logMessage(L_WARN, "BOOT1", "EEPROM not available");


    // ---------------------------------------------
    //
    // BOOT 2: Initialize fluids and actuators etc.
    //
    // ---------------------------------------------

    // TODO: Valve, TVC, pyro drivers




    // ---------------------------------------------
    //
    // BOOT 3: Sensor init and test
    //
    // ---------------------------------------------

    // Start sensor 
    logMessage(L_INFO, "BOOT3", "Initializing sensors...");

    // ACCELEROMETER 1 CHECK
    sensors.statusAccel = checkSensor("IMU1", imu1.begin());

    // TODO: GYRO 1 CHECK
    sensors.statusGyro = sensors.statusAccel;

    // Verify all sensor checks returned true (pass)
    sensors.allOk = sensors.statusAccel && sensors.statusGyro;

    logMessage(sensors.allOk ? L_INFO : L_ERROR, "BOOT3",
               sensors.allOk ? "Sensors initialized" : "One or more sensors FAILED, see above");


    logMessage(L_INFO, "BOOT3", "Sampling sensors...");


    // TODO: Check that all sensors read properly
    sensors.allOk = sensors.allOk && imu1.read(primaryImu);


    // Check if any sensors fail. In the flight loop there will be some non-required sensors where flight can continue
    logMessage(sensors.allOk ? L_PASS : L_FAIL, "BOOT3", sensors.allOk ? "OK" : "FAILED");
    if (!sensors.allOk)
        events.abort = true; // ABORT



    // DEV Log and display boot time. Used for debugging
    timestamps.setupCompleteTime = millis();
    timestamps.setupDuration = timestamps.setupCompleteTime - timestamps.bootTime;


    // ------------------------------------------------------------------------------------------
    //
    // BOOT 4 / PREFLIGHT: Wait for start request from ground station. Make a go/no-go decision.
    //
    // ------------------------------------------------------------------------------------------

    board::takeStartRequest(); // This consumes one pending request to ignore any requests made during boot.

    // Preserve a ground-station abort received while setup was running.
    if (board::takeAbortRequest()) {
        events.abort = true; // ABORT
    }


    // GO/NO-GO: check for abort condition
    if (handleAbort()) {
        return;
    }

    logMessage(L_STATE, "BOOT4", "SETUP COMPLETE");
    enterFlightStage(FlightStage::WaitingForStart);

    // Report flight telemetry separately from the engine command.
    board::reportFlightStatus(flightStage, burnElapsedMs);
    engine::setThrottle(requestedThrottle);
}

void loop() {

    // Read events from board and check for start
    board::poll();

    // External abort requests use the same latched abort path as sensor faults.
    if (board::takeAbortRequest()) {
        events.abort = true; // ABORT
    }

    const bool startRequested = board::takeStartRequest();
    const uint32_t now = millis();

    // Check sensor health every cycle
    if (!imu1.read(primaryImu)) {

        if (!events.abort)
            logMessage(L_ERROR, "IMU1", "Sensor read failed");
        sensors.allOk = false;
        events.abort = true;
    }

    // Abort takes priority over start and prevents the normal sequence from running
    if (handleAbort()) { return; }

    // ================================ FLIGHT SEQUENCE ===================================

    switch (flightStage) {
    case FlightStage::WaitingForStart:

        // PREFLIGHT: stays here indefinitely until start is confirmed and sensor health is good
        // A "start request" would be a button in the sim or 
        // a key/confimed command from ground station to begin flight

        requestedThrottle = 0;
        
        if (startRequested) {
            burnStartMs = now;
            burnElapsedMs = 0;

            // TODO: Eventually remove this and just start PID in burn phase
            requestedThrottle = BURN_THROTTLE;
            enterFlightStage(FlightStage::InFlight);
        }
        break;
    
    // ----------------
    //      HOVER
    // ----------------
    
    case FlightStage::InFlight:
        // POWERED SEGMENT: engine is burning and hover is being held for 15 seconds

        burnElapsedMs = static_cast<uint32_t>(now - burnStartMs);

        if (burnElapsedMs >= BURN_DURATION_MS) {

            // Move to landing/complete stage
            // TODO: how do we end the hover?
            burnElapsedMs = BURN_DURATION_MS;

            requestedThrottle = 0; // TODO: Real engine shutdown needs its own sequence.

            enterFlightStage(FlightStage::Complete);

        } else {

            requestedThrottle = BURN_THROTTLE;
        }

        // Additional start requests during the burn are consumed and ignored,
        // they should not restart the original timer
        break;

    case FlightStage::Complete:

        // POST-BURN: keep reporting and reading sensors, but remain OFF forever. Flight is complete.
        // TODO: safe all systems

        requestedThrottle = 0;
        break;

    case FlightStage::Booting:

        // Keep the engine off before a flight starts.
        requestedThrottle = 0;

        break;

    case FlightStage::Aborted:

        // handleAbort() processes this stage before the switch.
        break;
    }

    // Report flight telemetry separately from the engine command.
    board::reportFlightStatus(flightStage, burnElapsedMs);
    engine::setThrottle(requestedThrottle);
}

// Check sensor health and log a message.
bool checkSensor(const char* name, bool status, const char* src) {
    logMessage(L_INFO, src, name);
    logMessage(status ? L_PASS : L_FAIL, src, status ? "OK" : "FAILED");
    return status;
}
