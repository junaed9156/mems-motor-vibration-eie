#include <Arduino.h>
#include <Wire.h>
#include <MPU6050Custom.h>

// ============================================================
// ESP32 + MPU6050 firmware for collector_gui.py
//
// Serial protocol expected by the Python GUI:
//   S<ms>\n   -> start capture for <ms> milliseconds
//   X\n       -> abort current capture
//
// Device sends:
//   timestamp,accX,accY,accZ,gyrX,gyrY,gyrZ
//   <data rows...>
//   END
//
// Units:
//   timestamp = milliseconds from beginning of this capture
//   accel     = m/s^2
//   gyro      = rad/s
// ============================================================

#define I2C_SDA             21
#define I2C_SCL             23
#define I2C_CLOCK_HZ        400000UL

#define SERIAL_BAUD         115200UL

#define SAMPLE_RATE_HZ      100UL
#define SAMPLE_PERIOD_US    (1000000UL / SAMPLE_RATE_HZ)

#define MPU_ADDR_LOW        0x68
#define MPU_ADDR_HIGH       0x69

static const char *CSV_HEADER =
    "timestamp,accX,accY,accZ,gyrX,gyrY,gyrZ";

MPU6050Custom mpu;

static bool mpuReady = false;
static uint8_t mpuAddress = 0;

// Capture state
static bool capturing = false;
static uint32_t captureDurationMs = 0;
static uint32_t captureStartUs = 0;
static uint32_t nextSampleUs = 0;

// UART command parser
static char commandBuffer[32];
static size_t commandLength = 0;

// Prevent repeated error spam if the sensor temporarily fails.
static uint16_t consecutiveReadErrors = 0;


// ------------------------------------------------------------
// MPU6050 initialization
// ------------------------------------------------------------

static bool initMPU()
{
    Wire.begin(I2C_SDA, I2C_SCL, I2C_CLOCK_HZ);

    // Try both legal MPU-6050 addresses.
    if (mpu.begin(MPU_ADDR_LOW, &Wire, I2C_CLOCK_HZ))
    {
        mpuAddress = MPU_ADDR_LOW;
    }
    else if (mpu.begin(MPU_ADDR_HIGH, &Wire, I2C_CLOCK_HZ))
    {
        mpuAddress = MPU_ADDR_HIGH;
    }
    else
    {
        return false;
    }

    // Match the previous firmware configuration.
    if (!mpu.setAccelRange(MPU6050Custom::ACCEL_8G))
        return false;

    if (!mpu.setGyroRange(MPU6050Custom::GYRO_500DPS))
        return false;

    if (!mpu.setDLPF(MPU6050Custom::DLPF_5HZ))
        return false;

    // With DLPF_CFG 1..6, gyro output rate is 1 kHz.
    // 1000 / (1 + 9) = 100 Hz.
    if (!mpu.setSampleRateDivider(9))
        return false;

    return true;
}


// ------------------------------------------------------------
// Capture control
// ------------------------------------------------------------

static void endCapture()
{
    if (!capturing)
        return;

    capturing = false;

    // Python GUI uses exactly this terminator.
    Serial.println("END");
}


static void startCapture(uint32_t durationMs)
{
    if (!mpuReady)
    {
        Serial.println("ERR,MPU_NOT_READY");
        return;
    }

    // If a stream is already active, terminate it cleanly first.
    if (capturing)
        endCapture();

    if (durationMs == 0)
        durationMs = 1;

    captureDurationMs = durationMs;

    // Use micros() for scheduling accuracy.
    captureStartUs = micros();
    nextSampleUs = captureStartUs;

    consecutiveReadErrors = 0;
    capturing = true;

    // IMPORTANT: must exactly match HEADER_LINE in collector_gui.py.
    Serial.println(CSV_HEADER);
}


// ------------------------------------------------------------
// Command processing
// ------------------------------------------------------------

static void processCommand(char *cmd)
{
    if (cmd == nullptr || cmd[0] == '\0')
        return;

    if (cmd[0] == 'S')
    {
        // Protocol: S<duration_ms>
        char *endPtr = nullptr;
        unsigned long duration = strtoul(cmd + 1, &endPtr, 10);

        if (endPtr == (cmd + 1))
        {
            Serial.println("ERR,BAD_START_COMMAND");
            return;
        }

        startCapture((uint32_t)duration);
        return;
    }

    if (cmd[0] == 'X')
    {
        // Abort current stream. If active, endCapture() emits END.
        endCapture();
        return;
    }

    Serial.println("ERR,UNKNOWN_COMMAND");
}


static void serviceSerialCommands()
{
    while (Serial.available() > 0)
    {
        char c = (char)Serial.read();

        if (c == '\r')
            continue;

        if (c == '\n')
        {
            commandBuffer[commandLength] = '\0';
            processCommand(commandBuffer);
            commandLength = 0;
            continue;
        }

        if (commandLength < sizeof(commandBuffer) - 1)
        {
            commandBuffer[commandLength++] = c;
        }
        else
        {
            // Overflow: discard the malformed command.
            commandLength = 0;
            Serial.println("ERR,CMD_TOO_LONG");
        }
    }
}


// ------------------------------------------------------------
// 100 Hz MPU sampling
// ------------------------------------------------------------

static void serviceCapture()
{
    if (!capturing)
        return;

    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = nowUs - captureStartUs;

    // Capture duration reached.
    if (elapsedUs >= (captureDurationMs * 1000UL))
    {
        endCapture();
        return;
    }

    // Wrap-safe deadline comparison.
    if ((int32_t)(nowUs - nextSampleUs) < 0)
        return;

    MPU6050Custom::Data d;

    if (!mpu.read(d))
    {
        consecutiveReadErrors++;

        // Do not print numeric garbage into the CSV stream.
        // Stop after persistent sensor/I2C failure.
        if (consecutiveReadErrors >= 10)
        {
            Serial.println("ERR,MPU_READ_FAILED");
            endCapture();
        }

        // Keep scheduling forward even when one sample is lost.
        nextSampleUs += SAMPLE_PERIOD_US;
        return;
    }

    consecutiveReadErrors = 0;

    // Timestamp is relative to THIS capture, exactly what the GUI expects.
    const uint32_t timestampMs =
        (uint32_t)((micros() - captureStartUs) / 1000UL);

    // Keep the line reasonably short so 115200 baud can sustain 100 Hz.
    // 4 decimal places is adequate for MPU6050 data collection.
    Serial.printf(
        "%lu,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n",
        (unsigned long)timestampMs,
        d.ax,
        d.ay,
        d.az,
        d.gx,
        d.gy,
        d.gz
    );

    // Fixed-period scheduling avoids cumulative delay() drift.
    nextSampleUs += SAMPLE_PERIOD_US;

    // If UART/I2C ever delays us badly, do not burst multiple old samples.
    // Re-synchronize to the next future 10 ms slot.
    const uint32_t afterUs = micros();
    if ((int32_t)(afterUs - nextSampleUs) >= (int32_t)SAMPLE_PERIOD_US)
    {
        nextSampleUs = afterUs + SAMPLE_PERIOD_US;
    }
}


// ------------------------------------------------------------
// Arduino entry points
// ------------------------------------------------------------

void setup()
{
    Serial.begin(SERIAL_BAUD);

    // Python waits ~2 s after opening the serial port and flushes boot text,
    // so these startup messages will not interfere with capture framing.
    delay(100);

    mpuReady = initMPU();

    if (!mpuReady)
    {
        Serial.println("ERR,MPU6050_NOT_FOUND");
        Serial.println("ERR,CHECK_0x68_0x69_WIRING_POWER_AD0_PULLUPS");
        return;
    }

    Serial.printf(
        "READY,MPU6050,0x%02X,WHO_AM_I=0x%02X,SAMPLE_RATE=%lu\n",
        mpuAddress,
        mpu.whoAmI(),
        (unsigned long)SAMPLE_RATE_HZ
    );
}


void loop()
{
    // Command handling is always serviced, even while streaming,
    // so X\n can abort immediately.
    serviceSerialCommands();

    // Non-blocking sample scheduler.
    serviceCapture();
}
