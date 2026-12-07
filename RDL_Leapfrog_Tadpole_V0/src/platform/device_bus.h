#pragma once

#include <cstddef>
#include <cstdint>

namespace device_bus {

// Prepare the shared sensor bus once.
// Real mode uses I2C. HIL mode uses simulated sensor registers.
void begin();

// Write one sensor register and report whether the write succeeded.
bool writeRegister(uint8_t address, uint8_t reg, uint8_t value);

// Read up to 14 bytes into the supplied buffer.
// The sensor driver uses this same interface in real and HIL modes.
bool readRegisters(uint8_t address, uint8_t reg, uint8_t* bytes, std::size_t count);

// Convert two sensor bytes into a signed 16-bit value.
// The first byte contains the upper eight bits.
inline int16_t signedCount(const uint8_t* bytes) {

    const uint16_t upperByte = bytes[0];
    const uint16_t lowerByte = bytes[1];
    const uint16_t bits = static_cast<uint16_t>((upperByte << 8) | lowerByte);

    int32_t value = bits;

    if (value > 32767) {
        value -= 65536;
    }

    return static_cast<int16_t>(value);
}

}
