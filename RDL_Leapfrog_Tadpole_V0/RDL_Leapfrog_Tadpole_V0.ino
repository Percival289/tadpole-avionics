// Tadpole application entry point.
// setup() owns boot; loop() owns input handling, flight stages and engine timing.
// Device/board interfaces keep hardware and HIL transport out of this file.
#include "src/core/state.h"
#include "src/core/logger.h"
#include "src/devices/imu/lf_mpu6050.h"
#include "src/platform/board.h"
#include <cstdio>

const float codeVersion = 0.1f;
MPU6050 imu1(0x68);
ImuData primaryImu{};


// 15s burn duration hard-coded for now
constexpr uint32_t BurnDurationMs = 15000;

// TODO: Temporary hard set throttle value for testing
constexpr float BurnThrottle = 0.90f; // Thrust percentage to use

// TODO: Estimate
constexpr float RatedEngineThrustN = 2224.11f;

// Set to boot by default
FlightStage flightStage = FlightStage::Booting;

uint32_t burnStartMs = 0;
uint32_t burnElapsedMs = 0;
float requestedThrustN = 0;

bool checkSensor(const char* name, bool status);

// Logic for when flight stages switch. Runs once on stage switch and then in the loop() function the rest loops every tick.
// PID and continuous logic should NOT be here. This is for things like opening valves and firing the igniter.
void enterFlightStage(FlightStage next) {

  // Return if we try to switch to the current stage, this is what makes it run only once.
  if (next == flightStage) return;
  flightStage = next;
  events.preFlight = next == FlightStage::Booting || next == FlightStage::WaitingForStart;
  events.ready = next == FlightStage::WaitingForStart;

  switch (next) {

    case FlightStage::Booting:
      logMessage(L_STATE, "FLIGHT", "BOOTING");
      break;

    case FlightStage::WaitingForStart:
      logMessage(L_STATE, "FLIGHT", "READY FOR FLIGHT");
      break;

    case FlightStage::EngineBurn: {
      // Entering flight stage.

      // TODO: Open valves and start engine, etc.

      char message[96];
      std::snprintf(message, sizeof(message), "ENGINE BURN - %.0f%% thrust for %.3f seconds",
                    static_cast<double>(BurnThrottle * 100.0f), BurnDurationMs / 1000.0);
      logMessage(L_STATE, "FLIGHT", message);
      break;
    }

    case FlightStage::Complete:

      // TODO: Shutdown procedure goes here. Close valves etc.
      
      logMessage(L_STATE, "FLIGHT", "COMPLETE - All systems safed");
      break;

    case FlightStage::Aborted:
      events.abort = true;
      logMessage(L_FATAL, "FLIGHT", "ABORTED - engine OFF");
      break;

  }
}

// Both outputs originate in application state. The board only carries them to
// the selected backend; it never chooses a stage, throttle or burn duration.
void publishFlightOutputs() {

  board::reportFlightStatus(flightStage, burnElapsedMs);
  board::setEngineThrust(requestedThrustN);

}

void setup() {

  // BOOT 1: initialize board services and the normal text console. The board
  // interface also ensures a boot recorder is ready when that backend needs one.
  board::begin();
  requestedThrustN = 0;
  publishFlightOutputs();
  Serial.begin(115200);
  timestamps.bootTime = millis();


  // All serial display stuff, will change to transmit over radio link
  pinMode(pins.testRead, INPUT_PULLUP);
  delay(10);
  if (settings.testMode) { while (!Serial && millis() < 1000) {} }
  Serial.println(F("\n\n"));
  Serial.println(F("========================================"));
  Serial.println(F("|  ___ ____ ___  ___  ____ _    ____   |"));
  Serial.println(F("|   |  |__| |  \\ |__] |  | |    |___   |"));
  Serial.println(F("|   |  |  | |__/ |    |__| |___ |___   |"));
  Serial.println(F("|             Version 0.3              |"));
  Serial.println(F("========================================"));
  const char* color = settings.useSerialColors ? ANSI_COLORS[L_WARN] : "";
  const char* reset = settings.useSerialColors ? ANSI_RESET : "";
  Serial.printf("%s\n      *** DEVELOPMENT SOFTWARE ***\n", color);
  Serial.println("          NOT FLIGHT-QUALIFIED");
  Serial.printf("          BENCH TEST USE ONLY%s\n", reset);

  // In SIM mode or HIL
  if (settings.testMode || settings.HIL_mode) {
    Serial.println(F("\n------------------------------------------"));
    Serial.println(F("         Simulation mode enabled"));
    Serial.println(F("   Flight sequence requires explicit start"));
    Serial.println(F("------------------------------------------"));
  }

  // TODO: These are placeholders for EEPROM boot
  logMessage(L_INFO, "BOOT", "Checking for hot restart conditions");
  logMessage(L_WARN, "BOOT", "SD card not available");
  logMessage(L_INFO, "BOOT", "Reading EEPROM...");
  logMessage(L_WARN, "BOOT", "EEPROM not available");


  // TODO: Valve, TVC, pyro drivers


  // Init and read sensors
  logMessage(L_INFO, "SENSORS", "Initializing sensors...");

  sensors.statusAccel = checkSensor("IMU1", imu1.begin());
  sensors.statusGyro = sensors.statusAccel;
  sensors.allOK = sensors.statusAccel && sensors.statusGyro;

  logMessage(sensors.allOK ? L_INFO : L_ERROR, "SENSORS",
             sensors.allOK ? "Sensors initialized" : "One or more sensors FAILED, see above");

  logMessage(L_INFO, "SENSORS", "Sampling sensors...");
  sensors.allOK = sensors.allOK && imu1.read(primaryImu);

  logMessage(sensors.allOK ? L_PASS : L_FAIL, "SENSORS", sensors.allOK ? "OK" : "FAILED");
  if (!sensors.allOK) events.abort = true;
  
  // Log and display boot time. Used for debugging
  timestamps.setupCompleteTime = millis();
  timestamps.setupDuration = timestamps.setupCompleteTime - timestamps.bootTime;

  // BOOT 5 / PREFLIGHT: initialize to engine OFF and wait for a NEW start
  // request. Waiting is a stage, not a blocking while loop: sensor checks,
  // communication and status reporting must continue while the operator waits.

  board::takeStartRequest(); // Discard a request already pending during boot.

  if (events.abort) {

    // ABORT
    logMessage(L_FATAL, "BOOT", "FLIGHT ABORTED");
    enterFlightStage(FlightStage::Aborted);

  } else {

    logMessage(L_STATE, "BOOT", "SETUP COMPLETE");
    enterFlightStage(FlightStage::WaitingForStart);

  }

  // Send data to HIL?
  publishFlightOutputs();

}

void loop() {

  // Read events from board and check for start
  board::poll();
  const bool startRequested = board::takeStartRequest();
  const uint32_t now = millis();

  // Check sensor health every cycle
  if (!imu1.read(primaryImu)) {

    if (!events.abort) logMessage(L_ERROR, "IMU1", "Sensor read failed");
    sensors.allOK = false;
    events.abort = true; // ABORT

  }

  if (events.abort) {

    requestedThrustN = 0;
    enterFlightStage(FlightStage::Aborted);
    publishFlightOutputs();
    return;

  }


  // --------------------
  // FLIGHT SEQUENCE
  // --------------------

  switch (flightStage) {
    case FlightStage::WaitingForStart:

      // PREFLIGHT: stays here indefinitely until start is confirmed and sensor health is good
      requestedThrustN = 0;
      if (startRequested) {
        burnStartMs = now;
        burnElapsedMs = 0;

        // TODO: Eventually remove this and just start PID in burn phase
        requestedThrustN = RatedEngineThrustN * BurnThrottle;
        enterFlightStage(FlightStage::EngineBurn);
      }
      break;

    case FlightStage::EngineBurn:
      // POWERED SEGMENT: engine is burning and hover is being held for 15 seconds

      burnElapsedMs = static_cast<uint32_t>(now - burnStartMs);

      if (burnElapsedMs >= BurnDurationMs) {

        // Move to landing/complete stage
        // TODO: how do we end the hover?
        burnElapsedMs = BurnDurationMs;

        requestedThrustN = 0; // TODO: this does not work with liquid engine

        enterFlightStage(FlightStage::Complete);

      } else {

        requestedThrustN = RatedEngineThrustN * BurnThrottle;

      }

      // Additional start requests during the burn are consumed and ignored, they should not restart the original timer
      break;

    case FlightStage::Complete:

      // POST-BURN: keep reporting and reading sensors, but remain OFF forever. Flight is complete.
      // TODO: safe all systems

      requestedThrustN = 0;
      break;

    // TODO: Build an abort function here seperate from boot.
    // Boot should keep throttle zero and ABORT should execute planned abort procedures
    case FlightStage::Booting:
    case FlightStage::Aborted:

      // For now boot and abort just cut engine
      requestedThrustN = 0;
      break;
  }

  // Output info to actuators and HIL if running
  publishFlightOutputs();
}

// Check sensor health and log a message.
bool checkSensor(const char* name, bool status) {
  logMessage(L_INFO, "SENSORS", name);
  logMessage(status ? L_PASS : L_FAIL, "SENSORS", status ? "OK" : "FAILED");
  return status;
}
