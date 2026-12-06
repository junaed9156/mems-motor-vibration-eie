#pragma once

#include <Arduino.h>
#include <Wire.h>

class MPU6050Custom {
public:
    static constexpr uint8_t ADDRESS_AD0_LOW  = 0x68;
    static constexpr uint8_t ADDRESS_AD0_HIGH = 0x69;

    enum AccelRange : uint8_t {
        ACCEL_2G  = 0,
        ACCEL_4G  = 1,
        ACCEL_8G  = 2,
        ACCEL_16G = 3
    };

    enum GyroRange : uint8_t {
        GYRO_250DPS  = 0,
        GYRO_500DPS  = 1,
        GYRO_1000DPS = 2,
        GYRO_2000DPS = 3
    };

    // CONFIG.DLPF_CFG values.
    enum DLPF : uint8_t {
        DLPF_260HZ = 0,
        DLPF_184HZ = 1,
        DLPF_94HZ  = 2,
        DLPF_44HZ  = 3,
        DLPF_21HZ  = 4,
        DLPF_10HZ  = 5,
        DLPF_5HZ   = 6
    };

    struct RawData {
        int16_t ax;
        int16_t ay;
        int16_t az;
        int16_t temperature;
        int16_t gx;
        int16_t gy;
        int16_t gz;
    };

    struct Data {
        float ax;      // m/s^2
        float ay;      // m/s^2
        float az;      // m/s^2
        float gx;      // rad/s
        float gy;      // rad/s
        float gz;      // rad/s
        float tempC;   // degC
    };

    MPU6050Custom();

    // Call Wire.begin(...) yourself before this begin().
    bool begin(uint8_t address = ADDRESS_AD0_LOW,
               TwoWire *wire = &Wire,
               uint32_t i2cClock = 400000);

#if defined(ARDUINO_ARCH_ESP32)
    // ESP32 convenience overload: initializes the I2C bus on custom pins.
    bool begin(int sda, int scl,
               uint8_t address = ADDRESS_AD0_LOW,
               TwoWire *wire = &Wire,
               uint32_t i2cClock = 400000);
#endif

    bool isConnected();
    uint8_t whoAmI();

    bool reset();
    bool wake();
    bool sleep(bool enable = true);

    bool setAccelRange(AccelRange range);
    bool setGyroRange(GyroRange range);
    bool setDLPF(DLPF bandwidth);

    // Output rate:
    //   DLPF 0: gyro internal rate = 8 kHz
    //   DLPF 1..6: gyro internal rate = 1 kHz
    // sample rate = internal rate / (1 + divider)
    bool setSampleRateDivider(uint8_t divider);

    bool readRaw(RawData &out);
    bool read(Data &out);

    uint8_t address() const { return _address; }
    AccelRange accelRange() const { return _accelRange; }
    GyroRange gyroRange() const { return _gyroRange; }
    DLPF dlpf() const { return _dlpf; }

private:
    // Standard MPU-6050 register map addresses.
    static constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
    static constexpr uint8_t REG_CONFIG       = 0x1A;
    static constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
    static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
    static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
    static constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
    static constexpr uint8_t REG_WHO_AM_I     = 0x75;

    static constexpr float GRAVITY_MPS2 = 9.80665f;
    static constexpr float DEG_TO_RAD_F = 0.01745329251994329577f;

    TwoWire *_wire;
    uint8_t _address;
    AccelRange _accelRange;
    GyroRange _gyroRange;
    DLPF _dlpf;

    bool writeReg(uint8_t reg, uint8_t value);
    bool readReg(uint8_t reg, uint8_t &value);
    bool readRegs(uint8_t startReg, uint8_t *buffer, size_t length);

    float accelLsbPerG() const;
    float gyroLsbPerDps() const;
};
