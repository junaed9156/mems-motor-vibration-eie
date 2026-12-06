#include "MPU6050Custom.h"

MPU6050Custom::MPU6050Custom()
    : _wire(&Wire),
      _address(ADDRESS_AD0_LOW),
      _accelRange(ACCEL_2G),
      _gyroRange(GYRO_250DPS),
      _dlpf(DLPF_260HZ) {}

bool MPU6050Custom::begin(uint8_t address, TwoWire *wire, uint32_t i2cClock) {
    if (wire == nullptr) {
        return false;
    }

    _wire = wire;
    _address = address;
    _wire->setClock(i2cClock);

    // Basic ACK test first. This distinguishes an I2C/address/wiring problem
    // from an MPU register configuration problem.
    if (!isConnected()) {
        return false;
    }

    // WHO_AM_I reset value for MPU-6050 is normally 0x68.
    if (whoAmI() != 0x68) {
        return false;
    }

    // Device powers up in sleep. Select X gyro PLL as clock source and wake.
    // Allow time for the MEMS gyro/PLL to settle before normal reads.
    if (!wake()) {
        return false;
    }
    delay(35);

    if (!setAccelRange(ACCEL_8G)) {
        return false;
    }
    if (!setGyroRange(GYRO_500DPS)) {
        return false;
    }
    if (!setDLPF(DLPF_5HZ)) {
        return false;
    }

    return true;
}

#if defined(ARDUINO_ARCH_ESP32)
bool MPU6050Custom::begin(int sda, int scl, uint8_t address,
                          TwoWire *wire, uint32_t i2cClock) {
    if (wire == nullptr) {
        return false;
    }

    if (!wire->begin(sda, scl, i2cClock)) {
        return false;
    }

    return begin(address, wire, i2cClock);
}
#endif

bool MPU6050Custom::isConnected() {
    _wire->beginTransmission(_address);
    return (_wire->endTransmission() == 0);
}

uint8_t MPU6050Custom::whoAmI() {
    uint8_t value = 0xFF;
    if (!readReg(REG_WHO_AM_I, value)) {
        return 0xFF;
    }
    return value;
}

bool MPU6050Custom::reset() {
    if (!writeReg(REG_PWR_MGMT_1, 0x80)) {
        return false;
    }

    delay(100);
    return true;
}

bool MPU6050Custom::wake() {
    // CLKSEL = 1 (X-axis gyro PLL), SLEEP = 0
    return writeReg(REG_PWR_MGMT_1, 0x01);
}

bool MPU6050Custom::sleep(bool enable) {
    uint8_t value;
    if (!readReg(REG_PWR_MGMT_1, value)) {
        return false;
    }

    if (enable) {
        value |= 0x40;
    } else {
        value &= static_cast<uint8_t>(~0x40);
    }

    return writeReg(REG_PWR_MGMT_1, value);
}

bool MPU6050Custom::setAccelRange(AccelRange range) {
    uint8_t value;
    if (!readReg(REG_ACCEL_CONFIG, value)) {
        return false;
    }

    value &= static_cast<uint8_t>(~0x18);  // clear AFS_SEL[1:0]
    value |= (static_cast<uint8_t>(range) & 0x03) << 3;

    if (!writeReg(REG_ACCEL_CONFIG, value)) {
        return false;
    }

    _accelRange = range;
    return true;
}

bool MPU6050Custom::setGyroRange(GyroRange range) {
    uint8_t value;
    if (!readReg(REG_GYRO_CONFIG, value)) {
        return false;
    }

    value &= static_cast<uint8_t>(~0x18);  // clear FS_SEL[1:0]
    value |= (static_cast<uint8_t>(range) & 0x03) << 3;

    if (!writeReg(REG_GYRO_CONFIG, value)) {
        return false;
    }

    _gyroRange = range;
    return true;
}

bool MPU6050Custom::setDLPF(DLPF bandwidth) {
    uint8_t value;
    if (!readReg(REG_CONFIG, value)) {
        return false;
    }

    value &= static_cast<uint8_t>(~0x07);
    value |= static_cast<uint8_t>(bandwidth) & 0x07;

    if (!writeReg(REG_CONFIG, value)) {
        return false;
    }

    _dlpf = bandwidth;
    return true;
}

bool MPU6050Custom::setSampleRateDivider(uint8_t divider) {
    return writeReg(REG_SMPLRT_DIV, divider);
}

bool MPU6050Custom::readRaw(RawData &out) {
    uint8_t b[14];

    // One 14-byte burst read keeps accel/temp/gyro samples aligned better
    // than seven separate I2C transactions.
    if (!readRegs(REG_ACCEL_XOUT_H, b, sizeof(b))) {
        return false;
    }

    out.ax          = static_cast<int16_t>((b[0]  << 8) | b[1]);
    out.ay          = static_cast<int16_t>((b[2]  << 8) | b[3]);
    out.az          = static_cast<int16_t>((b[4]  << 8) | b[5]);
    out.temperature = static_cast<int16_t>((b[6]  << 8) | b[7]);
    out.gx          = static_cast<int16_t>((b[8]  << 8) | b[9]);
    out.gy          = static_cast<int16_t>((b[10] << 8) | b[11]);
    out.gz          = static_cast<int16_t>((b[12] << 8) | b[13]);

    return true;
}

bool MPU6050Custom::read(Data &out) {
    RawData raw;
    if (!readRaw(raw)) {
        return false;
    }

    const float accelScale = accelLsbPerG();
    const float gyroScale  = gyroLsbPerDps();

    out.ax = (static_cast<float>(raw.ax) / accelScale) * GRAVITY_MPS2;
    out.ay = (static_cast<float>(raw.ay) / accelScale) * GRAVITY_MPS2;
    out.az = (static_cast<float>(raw.az) / accelScale) * GRAVITY_MPS2;

    out.gx = (static_cast<float>(raw.gx) / gyroScale) * DEG_TO_RAD_F;
    out.gy = (static_cast<float>(raw.gy) / gyroScale) * DEG_TO_RAD_F;
    out.gz = (static_cast<float>(raw.gz) / gyroScale) * DEG_TO_RAD_F;

    // MPU-6050 temperature transfer function:
    // Temp[degC] = raw / 340 + 36.53
    out.tempC = static_cast<float>(raw.temperature) / 340.0f + 36.53f;

    return true;
}

bool MPU6050Custom::writeReg(uint8_t reg, uint8_t value) {
    _wire->beginTransmission(_address);
    _wire->write(reg);
    _wire->write(value);
    return (_wire->endTransmission() == 0);
}

bool MPU6050Custom::readReg(uint8_t reg, uint8_t &value) {
    return readRegs(reg, &value, 1);
}

bool MPU6050Custom::readRegs(uint8_t startReg, uint8_t *buffer, size_t length) {
    if (buffer == nullptr || length == 0) {
        return false;
    }

    _wire->beginTransmission(_address);
    _wire->write(startReg);

    // Repeated START: do not release the bus before the read phase.
    if (_wire->endTransmission(false) != 0) {
        return false;
    }

    const size_t received =
        _wire->requestFrom(static_cast<int>(_address),
                           static_cast<int>(length),
                           static_cast<int>(true));

    if (received != length) {
        // Drain anything that did arrive.
        while (_wire->available()) {
            (void)_wire->read();
        }
        return false;
    }

    for (size_t i = 0; i < length; ++i) {
        if (!_wire->available()) {
            return false;
        }
        buffer[i] = static_cast<uint8_t>(_wire->read());
    }

    return true;
}

float MPU6050Custom::accelLsbPerG() const {
    switch (_accelRange) {
        case ACCEL_2G:  return 16384.0f;
        case ACCEL_4G:  return 8192.0f;
        case ACCEL_8G:  return 4096.0f;
        case ACCEL_16G: return 2048.0f;
        default:        return 16384.0f;
    }
}

float MPU6050Custom::gyroLsbPerDps() const {
    switch (_gyroRange) {
        case GYRO_250DPS:  return 131.0f;
        case GYRO_500DPS:  return 65.5f;
        case GYRO_1000DPS: return 32.8f;
        case GYRO_2000DPS: return 16.4f;
        default:           return 131.0f;
    }
}
