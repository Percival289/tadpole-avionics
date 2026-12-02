#pragma once
#include "device_bus.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace device_bus {
// USB-independent MPU6050 register model. Initial mounting: sensor axes = body
// axes. Replace this assumption with the measured board mounting when known.
class ImuRegisters {
public:
    void sample(const float acceleration[3], const float gyro[3], float temperatureC) {
        for (int i = 0; i < 3; ++i) { acceleration_[i] = acceleration[i]; gyro_[i] = gyro[i]; }
        temperatureC_ = temperatureC;
    }
    bool write(uint8_t address, uint8_t reg, uint8_t value) {
        if (address != 0x68) return false;
        if (reg == 0x6B) {
            if (value & 0x80) { power_ = 0x40; accelConfig_ = gyroConfig_ = 0; }
            else power_ = value;
        } else if (reg == 0x1B) gyroConfig_ = value;
        else if (reg == 0x1C) accelConfig_ = value;
        else return false;
        return true;
    }
    bool read(uint8_t address, uint8_t reg, uint8_t* output, std::size_t count) const {
        if (address != 0x68 || !output || !count || count > 14) return false;
        if (count == 1) {
            if (reg == 0x75) { *output = 0x68; return true; }
            if (reg == 0x6B) { *output = power_; return true; }
            if (reg == 0x1B) { *output = gyroConfig_; return true; }
            if (reg == 0x1C) { *output = accelConfig_; return true; }
        }
        if ((power_ & 0x40) || reg < 0x3B || static_cast<unsigned>(reg) + count > 0x49) return false;
        const double accelScale = 16384.0 / (1u << ((accelConfig_ >> 3) & 3));
        const double gyroScales[]{131, 65.5, 32.8, 16.4};
        const double gyroScale = gyroScales[(gyroConfig_ >> 3) & 3];
        uint8_t registers[14]{};
        for (int i = 0; i < 3; ++i) {
            put(registers + i * 2, acceleration_[i] / 9.80665 * accelScale);
            put(registers + 8 + i * 2, gyro_[i] * 57.29577951308232 * gyroScale);
        }
        put(registers + 6, (temperatureC_ - 36.53) * 340);
        for (std::size_t i = 0; i < count; ++i) output[i] = registers[reg - 0x3B + i];
        return true;
    }
private:
    static void put(uint8_t* bytes, double counts) {
        const auto value = static_cast<int16_t>(std::lround(std::max(-32768.0, std::min(32767.0, counts))));
        const auto bits = static_cast<uint16_t>(value);
        bytes[0] = static_cast<uint8_t>(bits >> 8);
        bytes[1] = static_cast<uint8_t>(bits);
    }
    uint8_t power_ = 0x40, accelConfig_ = 0, gyroConfig_ = 0;
    float acceleration_[3]{}, gyro_[3]{}, temperatureC_ = 15;
};
}
