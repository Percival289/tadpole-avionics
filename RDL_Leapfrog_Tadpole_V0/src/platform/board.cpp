#include "board.h"
#include "device_bus.h"
#include "imu_registers.h"
#include "../core/state.h"
#include <Wire.h>
#include <LeapfrogHIL.h>

// Keep the boot console on Serial and HIL packets on SerialUSB1. This is a
// board build setting, independent of the runtime HIL_mode sensor selection.
#if defined(__IMXRT1062__) && !defined(USB_DUAL_SERIAL) && !defined(USB_TRIPLE_SERIAL)
#error "Tadpole requires USB Type: Dual Serial (usb=serial2); check the board configuration before uploading."
#endif

namespace {
bool hilMode = false;
device_bus::ImuRegisters imu;
hil::Parser parser;
hil::BoardStatusPayload status{};
uint32_t txSequence = 0, lastSampleMs = 0, lastHeartbeatMs = 0, lastStatusMs = 0;
uint64_t lastSampleUs = 0;
bool haveSample = false, beginRequested = false, setupReleased = false;
bool startRequested = false;
uint64_t lastCommandSampleUs = 0;

bool fresh() { return haveSample && static_cast<uint32_t>(millis() - lastSampleMs) <= 100; }

#if defined(USB_DUAL_SERIAL) || defined(USB_TRIPLE_SERIAL)
bool send(const hil::Frame& frame) {
    return SerialUSB1 && SerialUSB1.availableForWrite() >= static_cast<int>(frame.size) &&
           SerialUSB1.write(frame.bytes, frame.size) == frame.size;
}
void restart() {
    // Cortex-M7 SYSRESETREQ: resets the MCU and runs the normal Arduino entry.
    // This does not enter the programming bootloader or call setup() manually.
    __asm__ volatile("dsb" ::: "memory");
    SCB_AIRCR = 0x05FA0004;
    __asm__ volatile("dsb" ::: "memory");
    while (true) {}
}
void transportPoll() {
    for (int i = 0; i < 1024 && SerialUSB1.available(); ++i) {
        if (!parser.Feed(static_cast<uint8_t>(SerialUSB1.read()))) continue;
        if (parser.header.type == static_cast<uint8_t>(hil::PacketType::HostControl)) {
            hil::HostControlPayload control{};
            std::memcpy(&control, parser.payload, sizeof(control));
            if (control.command == static_cast<uint32_t>(hil::HostCommand::Restart)) restart();
            if (!setupReleased && control.sessionId &&
                control.command == static_cast<uint32_t>(hil::HostCommand::BeginBoot)) {
                status.sessionId = control.sessionId;
                beginRequested = true;
            }
            // Queue an input only. The sketch checks the current stage and
            // decides whether this request is allowed to start its sequence.
            if (setupReleased && control.sessionId == status.sessionId && status.sessionId &&
                control.command == static_cast<uint32_t>(hil::HostCommand::StartFlight))
                startRequested = true;
        } else if (parser.header.type == static_cast<uint8_t>(hil::PacketType::SensorData) && beginRequested) {
            hil::SensorPayload sample{};
            std::memcpy(&sample, parser.payload, sizeof(sample));
            if (!hil::ValidSensors(sample) || parser.header.timestampUs <= lastSampleUs) continue;
            imu.sample(sample.accelerationBodyMps2, sample.angularVelocityBodyRadps, sample.temperatureC);
            lastSampleUs = parser.header.timestampUs;
            lastSampleMs = millis();
            haveSample = true;
        }
    }
    const uint32_t now = millis();
    if (now - lastHeartbeatMs >= 250) {
        if (send(hil::Encode(hil::PacketType::Heartbeat,
                 hil::HeartbeatPayload{hil::FirmwareVersion, hil::SensorActuatorCapability | hil::TadpoleBootCapability},
                 txSequence++, static_cast<uint64_t>(now) * 1000))) lastHeartbeatMs = now;
    }
    if (now - lastStatusMs >= 100) {
        if (send(hil::Encode(hil::PacketType::BoardStatus, status, txSequence++, lastSampleUs))) lastStatusMs = now;
    }
}
#else
void transportPoll() {}
#endif
}

namespace board {
bool usingHil() { return hilMode; }
void begin() {
    hilMode = settings.HIL_mode; // Latch once; changing a live backend is unsupported.
    if (!hilMode) return;
    // USB is initialized by the Teensy core before setup(). Preserve all the
    // sketch's Serial output by opening its console before releasing this gate.
    const uint32_t start = millis();
    while (static_cast<uint32_t>(millis() - start) < 60000) {
        transportPoll();
        if (Serial && beginRequested && fresh()) {
            setupReleased = true;
            status.stage = static_cast<uint32_t>(hil::BootStage::SetupRunning);
            return;
        }
        delay(1);
    }
    // No valid input -> normal imu.begin()/read() fail; no fabricated success.
    setupReleased = true;
}
void poll() {
    if (!hilMode) return;
    status.stage = static_cast<uint32_t>(hil::BootStage::LoopRunning);
    transportPoll();
}
bool takeStartRequest() {
    const bool requested = startRequested;
    startRequested = false; // A held/repeated packet cannot act as a held button.
    return requested;
}
void reportFlightStatus(FlightStage stage, uint32_t burnElapsedMs) {
    status.flightStage = static_cast<uint32_t>(stage);
    status.burnElapsedMs = burnElapsedMs;
}
void setEngineThrust(float newtons) {
    // No throttle schedule or burn timer belongs here: this is just an output
    // adapter. Real valve/engine hardware output is not implemented yet.
    status.commandedThrustN = newtons;
    if (!hilMode) return;
#if defined(USB_DUAL_SERIAL) || defined(USB_TRIPLE_SERIAL)
    // Refresh once per new sensor sample, even when the output is unchanged.
    // Echoing the sample time lets the host expire a stalled flight computer.
    if (!fresh() || lastSampleUs == lastCommandSampleUs) return;
    const hil::ActuatorPayload output{hil::VehicleId, newtons, 0, 0, newtons > 0 ? hil::EnableEngine : 0};
    if (send(hil::Encode(hil::PacketType::ActuatorCommand, output, txSequence++, lastSampleUs)))
        lastCommandSampleUs = lastSampleUs;
#endif
}
}

namespace device_bus {
void begin() { if (!board::usingHil()) Wire.begin(); }
bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
    if (board::usingHil()) return fresh() && imu.write(address, reg, value);
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission(true) == 0;
}
bool readRegisters(uint8_t address, uint8_t reg, uint8_t* bytes, std::size_t count) {
    if (!bytes || !count || count > 14) return false;
    if (board::usingHil()) {
        // Called by the same driver used in flight; cache one immutable sample
        // through the complete register burst, including raw signed decoding.
        if (!fresh() || !imu.read(address, reg, bytes, count)) { ++status.imuReadFailures; return false; }
        if (reg == 0x3B && count == 14) {
            ++status.imuReads;
            for (int axis = 0; axis < 3; ++axis) {
                status.rawAccel[axis] = signedCount(bytes + axis * 2);
                status.rawGyro[axis] = signedCount(bytes + 8 + axis * 2);
            }
        }
        return true;
    }
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address, static_cast<uint8_t>(count), static_cast<uint8_t>(true)) != count) return false;
    for (std::size_t i = 0; i < count; ++i) {
        if (!Wire.available()) return false;
        bytes[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}
}
