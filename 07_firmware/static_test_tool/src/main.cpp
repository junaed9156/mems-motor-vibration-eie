// src/main.cpp  (PlatformIO project MPU_Static_Test)
// Firmware for the six-orientation static test of the ESP32 + MPU-6050 node
// (Antor & Han, EiE submission #46216, revision for Reviewer 2).
//
// Sensor configuration = the chain assumed in the paper (Sec. III.B):
//   accelerometer range  : selectable, default +-2 g  (send '2','4','8' or '6' for 16 g)
//   DLPF_CFG             : 1  -> accel bandwidth 184 Hz, internal rate 1 kHz
//   SMPLRT_DIV           : 0  -> output rate 1 kHz
//   gyro range           : +-500 deg/s (as in the vehicle firmware)
// Output: RAW 16-bit counts (no unit conversion in firmware), one text row per sample:
//   t_us,ax,ay,az,gx,gy,gz,temp
// Lines starting with '#' are header/status lines (firmware version, WHO_AM_I,
// register read-back). Keep this file unchanged and archive it with the data.
//
// Board: ESP32-WROOM-32D node, Arduino core for ESP32. Serial via FT232RL on header P1.
// I2C: SDA = GPIO21, SCL = GPIO23; the MPU-6050 is found at 0x68 or 0x69 by a bus scan.

#include <Arduino.h>
#include <Wire.h>

#define FW_VERSION   "static-test-1.1 (2026-12-06)"
#define I2C_SDA      21
#define I2C_SCL      23        // node wiring, as in the vehicle firmware (Fault Detection/src/main.cpp)
#define I2C_HZ       400000
#define BAUD         921600
#define PERIOD_US    1000      // 1 kHz polling

// MPU-6050 registers
#define R_SMPLRT_DIV   0x19
#define R_CONFIG       0x1A
#define R_GYRO_CONFIG  0x1B
#define R_ACCEL_CONFIG 0x1C
#define R_ACCEL_XOUT_H 0x3B
#define R_PWR_MGMT_1   0x6B
#define R_WHO_AM_I     0x75

uint8_t mpuAddr = 0;
int rangeG = 2;
bool streaming = false;
uint32_t nextT = 0;

void wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
uint8_t rd(uint8_t reg) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom(mpuAddr, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void scanBus() {
  Serial.print("# I2C devices:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      if ((a == 0x68 || a == 0x69) && mpuAddr == 0) mpuAddr = a;
    }
  }
  Serial.println();
}

uint8_t rangeBits(int g) {
  switch (g) { case 4: return 0x08; case 8: return 0x10; case 16: return 0x18; default: return 0x00; }
}

void configure(int g) {
  rangeG = (g == 4 || g == 8 || g == 16) ? g : 2;
  wr(R_PWR_MGMT_1, 0x01);            // wake up, PLL with X gyro as clock
  delay(100);
  wr(R_SMPLRT_DIV, 0x00);            // 1 kHz output
  wr(R_CONFIG, 0x01);                // DLPF_CFG = 1
  wr(R_GYRO_CONFIG, 0x08);           // +-500 deg/s
  wr(R_ACCEL_CONFIG, rangeBits(rangeG));
  delay(50);
  Serial.printf("# CONFIG range=+-%dg LSB_per_g=%d WHO_AM_I=0x%02X SMPLRT_DIV=0x%02X CONFIG=0x%02X GYRO_CONFIG=0x%02X ACCEL_CONFIG=0x%02X PWR_MGMT_1=0x%02X\n",
                rangeG, 32768 / rangeG, rd(R_WHO_AM_I), rd(R_SMPLRT_DIV), rd(R_CONFIG),
                rd(R_GYRO_CONFIG), rd(R_ACCEL_CONFIG), rd(R_PWR_MGMT_1));
}

void printHelp() {
  Serial.println("# commands: 2/4/8/6 = range +-2/4/8/16 g, s = start stream, x = stop, i = info");
}

void setup() {
  Serial.begin(BAUD);
  delay(300);
  Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ);
  Serial.printf("# FW %s\n", FW_VERSION);
  scanBus();
  if (mpuAddr == 0) {
    Serial.println("# ERROR: MPU-6050 not found at 0x68/0x69 - check I2C_SDA/I2C_SCL pins");
    return;
  }
  Serial.printf("# MPU address 0x%02X\n", mpuAddr);
  configure(2);
  printHelp();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '2') configure(2);
    else if (c == '4') configure(4);
    else if (c == '8') configure(8);
    else if (c == '6') configure(16);
    else if (c == 's') { streaming = true; Serial.println("# t_us,ax,ay,az,gx,gy,gz,temp"); nextT = micros(); }
    else if (c == 'x') { streaming = false; Serial.println("# stopped"); }
    else if (c == 'i') { Serial.printf("# FW %s\n", FW_VERSION); if (mpuAddr) configure(rangeG); }
  }
  if (!streaming || mpuAddr == 0) return;

  uint32_t now = micros();
  if ((int32_t)(now - nextT) < 0) return;
  nextT += PERIOD_US;

  uint8_t b[14];
  Wire.beginTransmission(mpuAddr); Wire.write(R_ACCEL_XOUT_H); Wire.endTransmission(false);
  Wire.requestFrom(mpuAddr, (uint8_t)14);
  for (int i = 0; i < 14; i++) b[i] = Wire.available() ? Wire.read() : 0;
  int16_t ax = (b[0] << 8) | b[1],  ay = (b[2] << 8) | b[3],  az = (b[4] << 8) | b[5];
  int16_t tp = (b[6] << 8) | b[7];
  int16_t gx = (b[8] << 8) | b[9],  gy = (b[10] << 8) | b[11], gz = (b[12] << 8) | b[13];
  Serial.printf("%lu,%d,%d,%d,%d,%d,%d,%d\n", (unsigned long)now, ax, ay, az, gx, gy, gz, tp);
}
