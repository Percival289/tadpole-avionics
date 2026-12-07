#include "board.h"
#include "engine_output.h"
#include "device_bus.h"
#include "imu_registers.h"
#include "../core/state.h"

#include <Wire.h>
#include <LeapfrogHIL.h>

// Serial carries readable console output. SerialUSB1 carries HIL packets.
// This USB setting is required even when the sensor mode is set to real.
#if defined(__IMXRT1062__) && !defined(USB_DUAL_SERIAL) && !defined(USB_TRIPLE_SERIAL)
#error "Tadpole requires USB Type: Dual Serial (usb=serial2); check the board configuration before uploading."
#endif

namespace {

// HIL connection settings.
constexpr uint32_t SENSOR_TIMEOUT_MS = 100;
constexpr uint32_t BOOT_WAIT_TIMEOUT_MS = 60000;
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 250;
constexpr uint32_t STATUS_INTERVAL_MS = 100;
constexpr int MAX_RECEIVE_BYTES = 1024;

constexpr std::size_t MAX_REGISTER_READ_BYTES = 14;

// Sensor model used only by the HIL backend.
device_bus::ImuRegisters imu;

// Incoming packet parser and outgoing board status.
hil::Parser parser;
hil::BoardStatusPayload status{};

bool hilMode = false;
bool haveSample = false;
bool beginRequested = false;
bool setupReleased = false;
bool startRequested = false;
bool abortRequested = false;

uint32_t transmitSequence = 0;
uint32_t lastSampleReceivedMs = 0;
uint32_t lastHeartbeatMs = 0;
uint32_t lastStatusMs = 0;

// The simulator's sensor timestamp is separate from the board's local clock.
uint64_t lastSensorTimestampUs = 0;
uint64_t lastCommandSampleUs = 0;

// Check that the simulator is still providing recent sensor data.
bool haveFreshSample() {

    if (!haveSample) {
        return false;
    }

    const uint32_t sampleAgeMs = millis() - lastSampleReceivedMs;

    return sampleAgeMs <= SENSOR_TIMEOUT_MS;
}

#if defined(USB_DUAL_SERIAL) || defined(USB_TRIPLE_SERIAL)

// Try to send a complete packet without waiting for USB buffer space.
bool send(const hil::Frame& frame) {

    if (!SerialUSB1) {
        return false;
    }

    const int availableBytes = SerialUSB1.availableForWrite();

    if (availableBytes < static_cast<int>(frame.size)) {
        return false;
    }

    const auto bytesWritten = SerialUSB1.write(frame.bytes, frame.size);

    return bytesWritten == frame.size;
}

// Reset the processor so Arduino runs setup() again.
// This does not build firmware, upload it or enter the programming bootloader.
void restartBoard() {

    __asm__ volatile("dsb" ::: "memory");
    SCB_AIRCR = 0x05FA0004;
    __asm__ volatile("dsb" ::: "memory");

    // Stay here until the processor reset takes effect.
    while (true) {
    }
}

// Handle a complete host-control packet from the parser.
void handleHostControl() {

    hil::HostControlPayload control{};
    std::memcpy(&control, parser.payload, sizeof(control));

    const auto command = static_cast<hil::HostCommand>(control.command);

    switch (command) {

    case hil::HostCommand::Restart:

        restartBoard();
        break;

    case hil::HostCommand::BeginBoot:

        // Accept the boot handshake only before setup has been released.
        if (!setupReleased && control.sessionId != 0) {
            status.sessionId = control.sessionId;
            beginRequested = true;
        }

        break;

    case hil::HostCommand::StartFlight:

        // Remember the input. The sketch decides whether to start its sequence.
        if (setupReleased && status.sessionId != 0 && control.sessionId == status.sessionId) {
            startRequested = true;
        }

        break;

    case hil::HostCommand::AbortFlight:

        // Accept only this session's request, including while boot is finishing.
        // The main sketch sets events.abort; transport does not run flight logic.
        if (status.sessionId != 0 && control.sessionId == status.sessionId) {
            abortRequested = true;
        }

        break;

    default:

        break;
    }
}

// Update the simulated IMU from one complete measurement packet.
void handleSensorData() {

    if (!beginRequested) {
        return;
    }

    hil::SensorPayload sample{};
    std::memcpy(&sample, parser.payload, sizeof(sample));

    if (!hil::ValidSensors(sample)) {
        return;
    }

    // Ignore repeated samples and samples older than the last accepted one.
    if (parser.header.timestampUs <= lastSensorTimestampUs) {
        return;
    }

    imu.sample(sample.accelerationBodyMps2, sample.angularVelocityBodyRadps, sample.temperatureC);

    lastSensorTimestampUs = parser.header.timestampUs;
    lastSampleReceivedMs = millis();
    haveSample = true;
}

// Process a limited amount of incoming data, then send any status packets due.
void transportPoll() {

    for (int bytesRead = 0; bytesRead < MAX_RECEIVE_BYTES && SerialUSB1.available(); ++bytesRead) {

        const uint8_t byte = static_cast<uint8_t>(SerialUSB1.read());
        const bool packetComplete = parser.Feed(byte);

        if (!packetComplete) {
            continue;
        }

        const auto packetType = static_cast<hil::PacketType>(parser.header.type);

        if (packetType == hil::PacketType::HostControl) {
            handleHostControl();
        } else if (packetType == hil::PacketType::SensorData) {
            handleSensorData();
        }
    }

    const uint32_t now = millis();

    // Heartbeat tells the simulator that this firmware is communicating.
    if (now - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS) {

        hil::HeartbeatPayload heartbeat{};
        heartbeat.firmwareVersion = hil::FirmwareVersion;
        heartbeat.capabilities = hil::SensorActuatorCapability | hil::TadpoleBootCapability | hil::AbortFlightCapability;

        const auto frame =
            hil::Encode(hil::PacketType::Heartbeat, heartbeat, transmitSequence, static_cast<uint64_t>(now) * 1000);

        ++transmitSequence;

        if (send(frame)) {
            lastHeartbeatMs = now;
        }
    }

    // Board status contains boot progress, flight stage and sensor diagnostics.
    if (now - lastStatusMs >= STATUS_INTERVAL_MS) {

        const auto frame = hil::Encode(hil::PacketType::BoardStatus, status, transmitSequence, lastSensorTimestampUs);

        ++transmitSequence;

        if (send(frame)) {
            lastStatusMs = now;
        }
    }
}

#else

// Builds without a second USB serial interface have no HIL transport.
void transportPoll() {}

#endif

}

namespace board {

// Return the mode chosen at the start of setup().
bool usingHil() { return hilMode; }


void begin() {

    // Get value from settings
    hilMode = settings.HIL_mode;

    // Real flight
    if (!hilMode) {
        return;
    }


    //================================ HIL ONLY =======================================

    // Wait for the simulator, console and fresh measurements before boot output.
    // The Teensy core has already initialized USB before Arduino calls setup().
    const uint32_t waitStartedMs = millis();

    while (static_cast<uint32_t>(millis() - waitStartedMs) < BOOT_WAIT_TIMEOUT_MS) {

        transportPoll();

        if (Serial && beginRequested && haveFreshSample()) {

            setupReleased = true;
            status.stage = static_cast<uint32_t>(hil::BootStage::SetupRunning);

            return;
        }

        delay(1);
    }

    // Continue after timeout. Normal sensor checks decide whether boot succeeds.
    setupReleased = true;
}

void poll() {

    // Real flight
    if (!hilMode) {
        return;
    }

    //================================ HIL ONLY =======================================

    status.stage = static_cast<uint32_t>(hil::BootStage::LoopRunning);
    transportPoll();

}

bool takeStartRequest() {

    const bool requested = startRequested;

    // Each pending request can be consumed only once.
    startRequested = false;

    return requested;
}

bool takeAbortRequest() {

    const bool requested = abortRequested;
    abortRequested = false;

    return requested;
}

void reportFlightStatus(FlightStage stage, uint32_t burnElapsedMs) {

    status.flightStage = static_cast<uint32_t>(stage);
    status.burnElapsedMs = burnElapsedMs;

    // TODO: Send telemetry and record to onboard storage

}

}

// Keep the output adapter beside the HIL transport so it can use the same
// connection, sensor timestamps and packet sequence without another manager.
namespace engine_output {

void writeThrust(float newtons) {

    // Report the requested command as telemetry; this is not measured thrust.
    status.commandedThrustN = newtons;

    // Real valve and engine output drivers are not implemented yet.
    if (!hilMode) {
        return;
    }

    //================================ HIL ONLY =======================================

#if defined(USB_DUAL_SERIAL) || defined(USB_TRIPLE_SERIAL)

    if (!haveFreshSample()) {
        return;
    }

    // Send at most one command per sensor sample.
    if (lastSensorTimestampUs == lastCommandSampleUs) {
        return;
    }

    hil::ActuatorPayload output{};
    output.vehicleId = hil::VehicleId;
    output.thrustNewtons = newtons;

    // Gimbal angles remain centered until the sketch supplies vectoring commands.
    output.gimbalXDegrees = 0;
    output.gimbalYDegrees = 0;

    if (newtons > 0) {
        output.flags = hil::EnableEngine;
    }

    // Echo the sensor timestamp so the simulator can reject stale commands.
    const auto frame = hil::Encode(hil::PacketType::ActuatorCommand, output, transmitSequence, lastSensorTimestampUs);

    ++transmitSequence;

    if (send(frame)) {
        lastCommandSampleUs = lastSensorTimestampUs;
    }

#endif
}

}

namespace device_bus {

void begin() {

    static bool initialized = false;

    if (initialized) {
        return;
    }

    // Initialize the sensor bus only once.
    initialized = true;

    if (!board::usingHil()) {
        Wire.begin();
    }
}

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {

    if (board::usingHil()) {

        if (!haveFreshSample()) {
            return false;
        }

        return imu.write(address, reg, value);
    }

    // Real hardware: send the register address followed by its new value.
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission(true) == 0;
}

bool readRegisters(uint8_t address, uint8_t reg, uint8_t* bytes, std::size_t count) {

    if (bytes == nullptr || count == 0 || count > MAX_REGISTER_READ_BYTES) {
        return false;
    }

    if (board::usingHil()) {

        // Read one consistent IMU sample through the same interface as real I2C.
        if (!haveFreshSample() || !imu.read(address, reg, bytes, count)) {
            ++status.imuReadFailures;

            return false;
        }

        // A complete IMU burst contains acceleration, temperature and gyro data.
        if (reg == 0x3B && count == MAX_REGISTER_READ_BYTES) {

            ++status.imuReads;

            for (int axis = 0; axis < 3; ++axis) {

                const int accelerationOffset = axis * 2;
                const int gyroOffset = 8 + axis * 2;

                status.rawAccel[axis] = signedCount(bytes + accelerationOffset);
                status.rawGyro[axis] = signedCount(bytes + gyroOffset);
            }
        }

        return true;
    }

    // Real hardware: select the register, then read without releasing the bus
    // between the address write and the data read.
    Wire.beginTransmission(address);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    const uint8_t requestedBytes = static_cast<uint8_t>(count);
    const auto receivedBytes = Wire.requestFrom(address, requestedBytes, static_cast<uint8_t>(true));

    if (receivedBytes != count) {
        return false;
    }

    for (std::size_t index = 0; index < count; ++index) {

        if (!Wire.available()) {
            return false;
        }

        bytes[index] = static_cast<uint8_t>(Wire.read());
    }

    return true;
}

}
