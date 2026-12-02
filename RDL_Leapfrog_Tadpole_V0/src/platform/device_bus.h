#pragma once
#include <cstddef>
#include <cstdint>
namespace device_bus {
void begin();
bool writeRegister(uint8_t address, uint8_t reg, uint8_t value);
bool readRegisters(uint8_t address, uint8_t reg, uint8_t* bytes, std::size_t count);
inline int16_t signedCount(const uint8_t* bytes) {
    const uint16_t bits = static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
    return static_cast<int16_t>(bits <= 32767 ? static_cast<int32_t>(bits) : static_cast<int32_t>(bits) - 65536);
}
}
