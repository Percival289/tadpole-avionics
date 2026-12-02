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

// This first sequence is intentionally open-loop: five seconds at a fixed
// requested thrust, followed by cutoff. It is not hover or landing control.
constexpr uint32_t BurnDurationMs = 5000;
constexpr float BurnThrottle = 1.00f; // Full rated thrust; duration remains five seconds.
// AviSim V1 src/core/vehicle_config.h: 500 lbf * 4.44822 N/lbf.
// Leapfrog System Requirements V3 ENG-1 specifies at least 500 lbf; this is
// the chosen simulation rating, not a measured engine performance curve.
constexpr float RatedEngineThrustN = 2224.11f;
FlightStage flightStage = FlightStage::Booting;
uint32_t burnStartMs = 0;
uint32_t burnElapsedMs = 0;
float requestedThrustN = 0;

bool checkSensor(const char* name, bool status);

// Record transitions once, rather than printing on every fast loop iteration.
// Keeping this helper in the sketch makes the application state machine visible.
void enterFlightStage(FlightStage next) {
  if (next == flightStage) return;
  flightStage = next;
  events.preFlight = next == FlightStage::Booting || next == FlightStage::WaitingForStart;
  events.ready = next == FlightStage::WaitingForStart;
  switch (next) {
    case FlightStage::Booting:
      logMessage(L_STATE, "FLIGHT", "BOOTING");
      break;
    case FlightStage::WaitingForStart:
      logMessage(L_STATE, "FLIGHT", "WAITING FOR START - engine OFF");
      break;
    case FlightStage::EngineBurn: {
      // Describe the configured command so a throttle edit cannot leave a
      // misleading fixed "100%" message in the boot console.
      char message[96];
      std::snprintf(message, sizeof(message), "ENGINE BURN - %.0f%% thrust for %.3f seconds",
                    static_cast<double>(BurnThrottle * 100.0f), BurnDurationMs / 1000.0);
      logMessage(L_STATE, "FLIGHT", message);
      break;
    }
    case FlightStage::Complete:
      logMessage(L_STATE, "FLIGHT", "COMPLETE - engine cutoff; reset required for another burn");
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

  // BOOT 2: retain the existing bench diagnostics. testMode controls logging;
  // it is separate from the explicit external request needed to start a burn.
  pinMode(pins.testRead, INPUT_PULLUP);
  delay(10);
  if (digitalRead(pins.testRead) == LOW || settings.testMode) {
    while (!Serial && millis() < 1000) {}
    settings.testMode = true;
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
    Serial.println(F("\n------------------------------------------"));
    Serial.println(F("         Simulation mode enabled"));
    Serial.println(F("   Flight sequence requires explicit start"));
    Serial.println(F("------------------------------------------"));
  }

  // BOOT 3: existing storage/recovery placeholders. These warnings are honest:
  // no SD/EEPROM restoration is being simulated or claimed as implemented.
  logMessage(L_INFO, "BOOT", "Checking for hot restart conditions");
  logMessage(L_WARN, "BOOT", "SD card not available");
  logMessage(L_INFO, "BOOT", "Reading EEPROM...");
  logMessage(L_WARN, "BOOT", "EEPROM not available");
  pinMode(2, OUTPUT);
  pinMode(3, OUTPUT);
  // Physical valve/TVC/pyro output drivers are future work. No engine GPIO
  // mapping is added for this sequence; requested thrust uses the board API.

  // BOOT 4: initialize and actually read the shared IMU driver. Failure follows
  // the ordinary flight abort path, regardless of where measurements originate.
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
  timestamps.setupCompleteTime = millis();
  timestamps.setupDuration = timestamps.setupCompleteTime - timestamps.bootTime;

  // BOOT 5 / PREFLIGHT: initialize to engine OFF and wait for a NEW start
  // request. Waiting is a stage, not a blocking while loop: sensor checks,
  // communication and status reporting must continue while the operator waits.
  board::takeStartRequest(); // Discard a request already pending during boot.
  if (events.abort) {
    logMessage(L_FATAL, "BOOT", "FLIGHT ABORTED");
    enterFlightStage(FlightStage::Aborted);
  } else {
    logMessage(L_STATE, "BOOT", "SETUP COMPLETE");
    enterFlightStage(FlightStage::WaitingForStart);
  }
  publishFlightOutputs();
}

void loop() {
  // LOOP 1 / INPUTS: service the board and consume an external start event.
  // The transport does not start anything; the switch below decides what it means.
  board::poll();
  const bool startRequested = board::takeStartRequest();
  const uint32_t now = millis();

  // LOOP 2 / HEALTH: keep sampling in EVERY stage, including waiting and after
  // cutoff. A sensor failure latches abort and requests engine OFF immediately.
  if (!imu1.read(primaryImu)) {
    if (!events.abort) logMessage(L_ERROR, "IMU1", "Sensor read failed");
    sensors.allOK = false;
    events.abort = true;
  }
  if (events.abort) {
    requestedThrustN = 0;
    enterFlightStage(FlightStage::Aborted);
    publishFlightOutputs();
    return;
  }

  // LOOP 3 / FLIGHT SEQUENCE: this is the ONLY authority for stages and timing.
  // No estimator, ignition delay, guidance, gimbal control or landing logic is
  // implied by this first test. Those belong here as later explicit stages.
  switch (flightStage) {
    case FlightStage::WaitingForStart:
      // PREFLIGHT: stay here indefinitely with zero thrust until an explicit
      // start event arrives after successful boot and healthy sensor sampling.
      requestedThrustN = 0;
      if (startRequested) {
        burnStartMs = now;
        burnElapsedMs = 0;
        requestedThrustN = RatedEngineThrustN * BurnThrottle;
        enterFlightStage(FlightStage::EngineBurn);
      }
      break;

    case FlightStage::EngineBurn:
      // POWERED SEGMENT: use the TEENSY clock and unsigned subtraction, which
      // also works across millis() rollover. Do not delay(5000): that would
      // stop sensor processing and prevent timely communication/failure checks.
      burnElapsedMs = static_cast<uint32_t>(now - burnStartMs);
      if (burnElapsedMs >= BurnDurationMs) {
        // CUTOFF: zero thrust in this same iteration, then latch completion.
        burnElapsedMs = BurnDurationMs;
        requestedThrustN = 0;
        enterFlightStage(FlightStage::Complete);
      } else {
        requestedThrustN = RatedEngineThrustN * BurnThrottle;
      }
      // Additional start requests during the burn are consumed and ignored;
      // they must never restart or extend the five-second timer.
      break;

    case FlightStage::Complete:
      // POST-BURN: keep reporting and reading sensors, but remain OFF forever.
      // There is deliberately no automatic restart, coast/landing stage or
      // second burn. Reset the flight computer for another complete sequence.
      requestedThrustN = 0;
      break;

    case FlightStage::Booting:
    case FlightStage::Aborted:
      // Defensive OFF state; normal setup never enters loop still booting.
      requestedThrustN = 0;
      break;
  }

  // LOOP 4 / OUTPUTS: refresh the selected actuator backend and report exactly
  // the stage chosen above. Flight logic never reads simulator truth or time.
  publishFlightOutputs();
}

// Normal boot diagnostic, shared by every backend.
bool checkSensor(const char* name, bool status) {
  logMessage(L_INFO, "SENSORS", name);
  logMessage(status ? L_PASS : L_FAIL, "SENSORS", status ? "OK" : "FAILED");
  return status;
}
