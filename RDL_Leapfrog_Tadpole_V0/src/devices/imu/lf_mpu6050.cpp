#include "lf_mpu6050.h"
#include "../../platform/device_bus.h"

MPU6050::MPU6050(uint8_t addr) : m_addr(addr) {}

bool MPU6050::begin() {
    device_bus::begin();
    // Explicit ranges: +/-2 g and +/-250 degrees/s, in both backends.
    return device_bus::writeRegister(m_addr, 0x6B, 0) && device_bus::writeRegister(m_addr, 0x1B, 0) &&
           device_bus::writeRegister(m_addr, 0x1C, 0);
}

bool MPU6050::read(ImuData& data) {
    uint8_t bytes[14]; // One coherent accelerometer/temperature/gyro burst.
    if (!device_bus::readRegisters(m_addr, 0x3B, bytes, sizeof(bytes)))
        return false;
    data = {static_cast<float>(device_bus::signedCount(bytes)),
            static_cast<float>(device_bus::signedCount(bytes + 2)),
            static_cast<float>(device_bus::signedCount(bytes + 4)),
            static_cast<float>(device_bus::signedCount(bytes + 8)),
            static_cast<float>(device_bus::signedCount(bytes + 10)),
            static_cast<float>(device_bus::signedCount(bytes + 12))};
    return true;
}

bool MPU6050::readAccel(ImuData& data) {
    uint8_t bytes[6];
    if (!device_bus::readRegisters(m_addr, 0x3B, bytes, sizeof(bytes)))
        return false;
    data.ax = device_bus::signedCount(bytes);
    data.ay = device_bus::signedCount(bytes + 2);
    data.az = device_bus::signedCount(bytes + 4);
    return true;
}

bool MPU6050::readGyro(ImuData& data) {
    uint8_t bytes[6];
    if (!device_bus::readRegisters(m_addr, 0x43, bytes, sizeof(bytes)))
        return false;
    data.gx = device_bus::signedCount(bytes);
    data.gy = device_bus::signedCount(bytes + 2);
    data.gz = device_bus::signedCount(bytes + 4);
    return true;
}
