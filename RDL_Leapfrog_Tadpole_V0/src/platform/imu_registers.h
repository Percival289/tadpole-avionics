#pragma once

#include "device_bus.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace device_bus {

// Simulated MPU6050 registers used by HIL.
// The normal sensor driver reads these just as it reads the real chip.
// Sensor axes currently match vehicle body axes.
class ImuRegisters {

  public:
    // Store the latest acceleration, angular velocity and temperature from the sim.
    void sample(const float acceleration[3], const float angularVelocity[3], float temperatureC) {

        for (int axis = 0; axis < 3; ++axis) {
            m_acceleration[axis] = acceleration[axis];
            m_angularVelocity[axis] = angularVelocity[axis];
        }

        m_temperatureC = temperatureC;
    }

    // Apply the configuration writes used by our MPU6050 driver.
    bool write(uint8_t address, uint8_t reg, uint8_t value) {

        if (address != DEVICE_ADDRESS) {
            return false;
        }

        switch (reg) {

        case POWER_REGISTER:

            if (value & RESET_FLAG) {

                m_powerManagement = SLEEP_FLAG;
                m_accelerometerConfig = 0;
                m_gyroConfig = 0;

            } else {

                m_powerManagement = value;
            }

            break;

        case GYRO_CONFIG_REGISTER:

            m_gyroConfig = value;
            break;

        case ACCELEROMETER_CONFIG_REGISTER:

            m_accelerometerConfig = value;
            break;

        default:

            return false;
        }

        return true;
    }

    // Return configuration registers or a portion of the measurement bytes.
    bool read(uint8_t address, uint8_t reg, uint8_t* output, std::size_t count) const {

        if (address != DEVICE_ADDRESS || output == nullptr || count == 0 || count > MEASUREMENT_BYTE_COUNT) {
            return false;
        }

        // Configuration and identity registers can be read while the chip sleeps.
        if (count == 1) {

            switch (reg) {

            case IDENTITY_REGISTER:

                *output = DEVICE_ADDRESS;
                return true;

            case POWER_REGISTER:

                *output = m_powerManagement;
                return true;

            case GYRO_CONFIG_REGISTER:

                *output = m_gyroConfig;
                return true;

            case ACCELEROMETER_CONFIG_REGISTER:

                *output = m_accelerometerConfig;
                return true;

            default:

                break;
            }
        }

        const bool sleeping = (m_powerManagement & SLEEP_FLAG) != 0;
        const bool outsideMeasurementRegisters =
            reg < FIRST_MEASUREMENT_REGISTER || static_cast<unsigned>(reg) + count > AFTER_LAST_MEASUREMENT_REGISTER;

        if (sleeping || outsideMeasurementRegisters) {
            return false;
        }

        // The range bits select how many raw counts represent each unit.
        const unsigned accelerationRange = (m_accelerometerConfig >> 3) & 3;
        const double accelerationScale = 16384.0 / (1u << accelerationRange);

        const unsigned gyroRange = (m_gyroConfig >> 3) & 3;
        const double GYRO_SCALES[]{131, 65.5, 32.8, 16.4};
        const double gyroScale = GYRO_SCALES[gyroRange];

        // Layout: 6 acceleration bytes, 2 temperature bytes, 6 gyro bytes.
        uint8_t measurementBytes[MEASUREMENT_BYTE_COUNT]{};

        for (int axis = 0; axis < 3; ++axis) {

            const int accelerationOffset = axis * 2;
            const int gyroOffset = 8 + axis * 2;

            const double accelerationCounts = m_acceleration[axis] / GRAVITY_MPS2 * accelerationScale;
            const double gyroCounts = m_angularVelocity[axis] * RADIANS_TO_DEGREES * gyroScale;

            writeSignedValue(measurementBytes + accelerationOffset, accelerationCounts);
            writeSignedValue(measurementBytes + gyroOffset, gyroCounts);
        }

        const double temperatureCounts = (m_temperatureC - 36.53) * 340;

        writeSignedValue(measurementBytes + 6, temperatureCounts);

        // Copy only the registers requested by the sensor driver.
        const unsigned startOffset = reg - FIRST_MEASUREMENT_REGISTER;

        for (std::size_t index = 0; index < count; ++index) {
            output[index] = measurementBytes[startOffset + index];
        }

        return true;
    }

  private:
    static constexpr uint8_t DEVICE_ADDRESS = 0x68;

    static constexpr uint8_t IDENTITY_REGISTER = 0x75;
    static constexpr uint8_t POWER_REGISTER = 0x6B;
    static constexpr uint8_t GYRO_CONFIG_REGISTER = 0x1B;
    static constexpr uint8_t ACCELEROMETER_CONFIG_REGISTER = 0x1C;

    static constexpr uint8_t FIRST_MEASUREMENT_REGISTER = 0x3B;
    static constexpr uint8_t AFTER_LAST_MEASUREMENT_REGISTER = 0x49;
    static constexpr std::size_t MEASUREMENT_BYTE_COUNT = 14;

    static constexpr uint8_t SLEEP_FLAG = 0x40;
    static constexpr uint8_t RESET_FLAG = 0x80;

    static constexpr double GRAVITY_MPS2 = 9.80665;
    static constexpr double RADIANS_TO_DEGREES = 57.29577951308232;

    // Limit the value to the sensor's signed range, then store the upper byte first.
    static void writeSignedValue(uint8_t* bytes, double counts) {

        const double limitedCounts = std::max(-32768.0, std::min(32767.0, counts));
        const auto value = static_cast<int16_t>(std::lround(limitedCounts));
        const auto bits = static_cast<uint16_t>(value);

        bytes[0] = static_cast<uint8_t>(bits >> 8);
        bytes[1] = static_cast<uint8_t>(bits);
    }

    // Start asleep, matching the chip's power-on state.
    uint8_t m_powerManagement = SLEEP_FLAG;
    uint8_t m_accelerometerConfig = 0;
    uint8_t m_gyroConfig = 0;

    float m_acceleration[3]{};
    float m_angularVelocity[3]{};
    float m_temperatureC = 15;
};

}
