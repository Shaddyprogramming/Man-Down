// ScreamDetectorESP32.ino - scream detection on an ESP32 with an INMP441 I2S microphone.
// Uses scream_detector.h + scream_model.h from train_scream_detector.ipynb. No libraries needed.
//
// Wiring (INMP441 -> ESP32 / ESP32-S3):  VDD -> 3V3,  GND -> GND,  L/R -> GND (left channel),
//                                         SCK -> GPIO 4,  WS -> GPIO 5,  SD -> GPIO 18.  (any free GPIOs work, change them below)
//
// Works with Arduino-ESP32 3.x (ESP_I2S.h) and 2.x (driver/i2s.h). Needs a board with two cores (ESP32, ESP32-S3):
// the microphone is read by its own task, the network runs in loop().
//
// Tuning: the serial monitor prints once per second the scream probability and the loudness of the last window.
//   - nothing is analysed below SCREAM_MIN_RMS (see scream_model.h): in a quiet room the level should be below it
//   - a shout one metre from the microphone should read well above it; if the microphone is too quiet or clips,
//     change MIC_SHIFT (13 = twice as sensitive, 15 = half)
// The network scales every window to the same loudness, so the exact gain does not matter, only the gate does.

#include <math.h>
#include "scream_detector.h"
#include "scream_test_data.h"      // test data for the self-test at start-up (delete both lines to save flash)

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #include <ESP_I2S.h>
  I2SClass i2s;
  #define NEW_I2S 1
#else
  #include "driver/i2s.h"
  #define NEW_I2S 0
#endif

#define I2S_BCLK_PIN 4
#define I2S_WS_PIN   5
#define I2S_SD_PIN   18
#define ALARM_PIN    2             // on-board LED of most ESP32 DevKits (or a buzzer)
#define BUTTON_PIN   0             // BOOT button: cancels an alarm during the cancel window
#define MIC_SHIFT    14            // INMP441: 24 valid bits in a 32-bit word. >> 16 gives 16 bit, >> 14 is 4x (12 dB) more sensitive
#define CANCEL_MS    10000UL       // after a scream the LED blinks this long; press the button to cancel
#define ALARM_MS     15000UL       // then the alarm stays on this long

ScreamDetector detector;           // about 75 KB of RAM

// ---- microphone ------------------------------------------------------------------------------------------------
static void mic_begin() {
#if NEW_I2S
  i2s.setPins(I2S_BCLK_PIN, I2S_WS_PIN, -1, I2S_SD_PIN);       // bclk, ws, data out (unused), data in
  if (!i2s.begin(I2S_MODE_STD, SCREAM_SAMPLE_RATE_HZ, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    Serial.println("I2S microphone failed to start");
    while (true) delay(1000);
  }
#else
  i2s_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = SCREAM_SAMPLE_RATE_HZ;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  i2s_pin_config_t pins;
  memset(&pins, 0, sizeof(pins));
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = I2S_BCLK_PIN;
  pins.ws_io_num = I2S_WS_PIN;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = I2S_SD_PIN;
  i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pins);
#endif
}

static int mic_read(int32_t* buffer, int count) {              // blocks; returns the number of samples read
#if NEW_I2S
  return (int)(i2s.readBytes((char*)buffer, count * 4) / 4);
#else
  size_t bytes = 0;
  i2s_read(I2S_NUM_0, buffer, count * 4, &bytes, portMAX_DELAY);
  return (int)(bytes / 4);
#endif
}

static void capture_task(void*) {
  int32_t raw[256];
  int16_t pcm[256];
  for (;;) {
    const int n = mic_read(raw, 256);
    for (int i = 0; i < n; i++) {
      int32_t v = raw[i] >> MIC_SHIFT;
      pcm[i] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
    }
    detector.push(pcm, n);
  }
}

// ---- self-test: the network and the feature code on test data from the notebook ---------------------------------
static void self_test() {
  int ok = 0;
  for (int i = 0; i < SCREAM_TEST_WINDOWS; i++) {
    const uint32_t t0 = micros();
    const float p = detector.predict(SCREAM_TEST_WINDOW_DATA[i]);
    const uint32_t us = micros() - t0;
    const bool same = fabsf(p - SCREAM_TEST_EXPECTED[i]) < 2e-3f;
    ok += same;
    Serial.printf("test window %d: expected %.4f got %.4f %s  (%.0f ms)\n", i, SCREAM_TEST_EXPECTED[i], p, same ? "OK" : "MISMATCH", us / 1000.0f);
  }
  detector.reset();
  long alarm_at = -1;
  for (int i = 0; i < SCREAM_TEST_RECORDING_LENGTH; i++)
    if (detector.addSample(SCREAM_TEST_RECORDING[i]) && alarm_at < 0) alarm_at = i;
  detector.reset();
  const bool same = alarm_at == SCREAM_TEST_RECORDING_ALARM;
  Serial.printf("test recording: alarm expected at sample %ld, got %ld %s\n", (long)SCREAM_TEST_RECORDING_ALARM, alarm_at, same ? "OK" : "MISMATCH");
  Serial.printf("self-test: %s\n", (ok == SCREAM_TEST_WINDOWS && same) ? "passed" : "FAILED - re-export the files from the notebook");
}

// ---- alarm: LED blinks during the cancel window, then stays on ---------------------------------------------------
enum State { IDLE, PENDING, ALARMING };
State state = IDLE;
uint32_t state_since = 0;

static void on_scream() {
  Serial.printf("SCREAM DETECTED (p = %.2f) - press the button within %lu s to cancel\n", detector.probability(), CANCEL_MS / 1000);
  state = PENDING;
  state_since = millis();
}

void setup() {
  Serial.begin(115200);
  pinMode(ALARM_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  delay(500);
  self_test();
  mic_begin();
  xTaskCreatePinnedToCore(capture_task, "mic", 4096, NULL, 3, NULL, 0);
  Serial.printf("Scream detector: %d Hz, window %.1f s every %.2f s, threshold %.2f, %d windows in a row\n",
                SCREAM_SAMPLE_RATE_HZ, SCREAM_WINDOW / (float)SCREAM_SAMPLE_RATE_HZ, SCREAM_STEP / (float)SCREAM_SAMPLE_RATE_HZ,
                SCREAM_THRESHOLD, SCREAM_CONSECUTIVE);
}

void loop() {
  static uint32_t last_print = 0, last_ms = 0;
  const uint32_t t0 = micros();
  const bool scream = detector.process();
  const uint32_t us = micros() - t0;
  if (us > 5000) last_ms = us / 1000;                          // the network ran
  if (scream && state == IDLE) on_scream();

  const uint32_t now = millis();
  if (state == PENDING) {
    digitalWrite(ALARM_PIN, (now / 150) % 2);
    if (digitalRead(BUTTON_PIN) == LOW) {
      Serial.println("cancelled");
      state = IDLE;
    } else if (now - state_since > CANCEL_MS) {
      Serial.println("ALARM");                                 // send your SMS / BLE / MQTT message here
      state = ALARMING;
      state_since = now;
    }
  } else if (state == ALARMING) {
    digitalWrite(ALARM_PIN, HIGH);
    if (now - state_since > ALARM_MS) state = IDLE;
  } else {
    digitalWrite(ALARM_PIN, LOW);
  }

  if (now - last_print >= 1000) {
    last_print = now;
    Serial.printf("p(scream) %.2f   level %.3f (gate %.3f)   %lu ms per window\n", detector.probability(), detector.level(), (float)SCREAM_MIN_RMS, (unsigned long)last_ms);
  }
  delay(10);
}
