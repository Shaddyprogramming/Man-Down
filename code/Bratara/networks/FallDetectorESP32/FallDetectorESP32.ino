// FallDetectorESP32.ino - fall detection on an ESP32 worn on the LEFT wrist, with an MPU6050 (I2C).
// Uses fall_detector.h + fall_model.h from train_fall_detector.ipynb. No libraries needed (Wire is built in).
//
// Wiring (ESP32 DevKit): MPU6050 VCC -> 3V3, GND -> GND, SDA -> GPIO 21, SCL -> GPIO 22.
//
// Mounting: strap the board firmly to the LEFT wrist, like a watch. Its orientation does not matter (the network was
// trained with the sensor turned every possible way). Upload once with CHECK_AXES 1 to check the sensor: at rest the
// three accelerations must add up to about 1 g (for example arm hanging: one axis about +-1 g, the others near 0).

#include <Wire.h>
#include "fall_detector.h"
#include "fall_test_data.h"      // test windows + one test fall, for the self-test at start-up

#define CHECK_AXES 0            // 1: only print the mapped axes, to check the mounting
#define SDA_PIN 21
#define SCL_PIN 22
#define ALARM_PIN 2             // on-board LED of most ESP32 DevKits
const uint8_t MPU_ADDR = 0x68;

// Sensor axes as delivered to the network. Any orientation works; keep the default unless your board swaps axes
// between accelerometer and gyroscope (they must be the same x, y, z).
// If you change signs, change an even number of them: an odd number mirrors the sensor (= a right-wrist device).
const int   AXIS_SOURCE[3] = {0, 1, 2};
const float AXIS_SIGN[3]   = {+1.0f, +1.0f, +1.0f};

const float ACC_LSB_PER_G = 2048.0f;     // +-16 g
const float GYRO_LSB_PER_DPS = 16.4f;    // +-2000 deg/s
const uint32_t PERIOD_US = 1000000UL / FALL_SAMPLE_RATE_HZ;

FallDetector detector;
uint32_t next_sample_us;
uint32_t alarm_until_ms = 0;

// Runs the network on test data from the notebook and compares with the notebook's answers.
static void self_test() {
  int ok = 0;
  for (int i = 0; i < FALL_TEST_WINDOWS; i++) {
    float p = detector.predict(&FALL_TEST_WINDOW_DATA[i][0][0]);
    bool same = fabsf(p - FALL_TEST_EXPECTED[i]) < 1e-3f;
    ok += same;
    Serial.printf("test window %d: expected %.4f got %.4f %s\n", i, FALL_TEST_EXPECTED[i], p, same ? "OK" : "MISMATCH");
  }
  detector.reset();
  long alarm_at = -1;
  uint32_t start = micros();
  for (int i = 0; i < FALL_TEST_RECORDING_LENGTH; i++) {
    const float* s = FALL_TEST_RECORDING[i];
    if (detector.addSample(s[0], s[1], s[2], s[3], s[4], s[5]) && alarm_at < 0) alarm_at = i;
  }
  uint32_t taken = micros() - start;
  detector.reset();
  bool same = alarm_at == FALL_TEST_RECORDING_ALARM;
  Serial.printf("test fall recording: alarm expected at sample %ld, got %ld %s (%.1f ms per window)\n",
                (long)FALL_TEST_RECORDING_ALARM, alarm_at, same ? "OK" : "MISMATCH",
                taken / 1000.0f / ((FALL_TEST_RECORDING_LENGTH - FALL_WINDOW) / FALL_STEP + 1));
  Serial.printf("self-test: %s\n", (ok == FALL_TEST_WINDOWS && same) ? "passed" : "FAILED - re-export the files from the notebook");
}

static void mpu_write(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

static bool mpu_read(float acc[3], float gyro[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                                   // ACCEL_XOUT_H .. GYRO_ZOUT_L
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; i++) raw[i] = (int16_t)((Wire.read() << 8) | Wire.read());
  float a[3] = {raw[0] / ACC_LSB_PER_G, raw[1] / ACC_LSB_PER_G, raw[2] / ACC_LSB_PER_G};
  float g[3] = {raw[4] / GYRO_LSB_PER_DPS, raw[5] / GYRO_LSB_PER_DPS, raw[6] / GYRO_LSB_PER_DPS};
  for (int i = 0; i < 3; i++) {                       // sensor axes as the network gets them
    acc[i] = AXIS_SIGN[i] * a[AXIS_SOURCE[i]];
    gyro[i] = AXIS_SIGN[i] * g[AXIS_SOURCE[i]];
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(ALARM_PIN, OUTPUT);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  mpu_write(0x6B, 0x01);      // PWR_MGMT_1: wake up, gyro X clock
  delay(100);
  mpu_write(0x1A, 0x05);      // CONFIG: low-pass filter 10 Hz (the model sees 25 Hz samples)
  mpu_write(0x19, 0x00);      // SMPLRT_DIV: 1 kHz internal; we read every 40 ms
  mpu_write(0x1B, 0x18);      // GYRO_CONFIG: +-2000 deg/s
  mpu_write(0x1C, 0x18);      // ACCEL_CONFIG: +-16 g
  self_test();
  Serial.printf("Fall detector: %d Hz, window %.1f s, threshold %.2f\n",
                FALL_SAMPLE_RATE_HZ, FALL_WINDOW / (float)FALL_SAMPLE_RATE_HZ, FALL_THRESHOLD);
  next_sample_us = micros();
}

void loop() {
  if ((int32_t)(micros() - next_sample_us) < 0) return;
  next_sample_us += PERIOD_US;

  float acc[3], gyro[3];
  if (!mpu_read(acc, gyro)) {
    Serial.println("MPU6050 not answering - check wiring");
    delay(500);
    return;
  }

#if CHECK_AXES
  static int n = 0;
  if (++n % FALL_SAMPLE_RATE_HZ == 0)
    Serial.printf("ax %+.2f  ay %+.2f  az %+.2f g  (|a| %.2f g, about 1 at rest)   gx %+7.1f  gy %+7.1f  gz %+7.1f dps\n",
                  acc[0], acc[1], acc[2], sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]), gyro[0], gyro[1], gyro[2]);
#else
  uint32_t start = micros();
  bool fall = detector.addSample(acc[0], acc[1], acc[2], gyro[0], gyro[1], gyro[2]);
  uint32_t taken = micros() - start;
  if (fall) {
    Serial.printf("FALL DETECTED (p = %.2f)\n", detector.probability());
    alarm_until_ms = millis() + 10000;
  }
  static int n = 0;
  if (++n % FALL_SAMPLE_RATE_HZ == 0)
    Serial.printf("p(fall) %.2f   (%lu us per step)\n", detector.probability(), (unsigned long)taken);
  digitalWrite(ALARM_PIN, millis() < alarm_until_ms ? HIGH : LOW);
#endif
}
