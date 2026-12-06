// =============================================================================
//  cfg_tag.h  -  Bracelet (ESP32-C3 SuperMini)
//  (included through config.h only)
// -----------------------------------------------------------------------------
//  Do not use GPIO2/8/9 (boot strapping; 8 = on-board LED, 9 = BOOT button).
//  GPIO20/21 are UART0; Serial runs on USB CDC, so UART0 is free: GPIO20
//  drives the buzzer. GPIO21 (U0TXD) still prints the ROM boot log: keep it free.
// =============================================================================
#pragma once

#include <stdint.h>

#include "../blink_pattern.h"

namespace cfg {
namespace tag {

// ------------------------------------------------------------------ pins
inline constexpr int PIN_I2C_SDA = 6;
inline constexpr int PIN_I2C_SCL = 7;
inline constexpr int PIN_IMU_INT = 5;    // data-ready (wiring diagram: MPU INT -> GPIO5)
inline constexpr int PIN_PULSE   = 0;    // ADC1 only (ADC2 is unusable with Wi-Fi on)
inline constexpr int PIN_BUTTON  = 4;    // to GND, INPUT_PULLUP
inline constexpr int PIN_LED     = 10;   // external LED, active HIGH (replaces vibration motor)
inline constexpr int PIN_BUZZER  = 20;   // buzzer between GPIO20 and GND (pin HIGH / tone = sound)

// ------------------------------------------------------------------ serial
inline constexpr uint32_t SERIAL_BAUD = 115200;   // USB CDC ignores it, kept for UART builds

// ------------------------------------------------------------------ IMU (MPU-6500)
// Rate and full-scale ranges MUST match the training data (see model_contract.h).
inline constexpr uint32_t I2C_HZ            = 400000;
inline constexpr uint8_t  IMU_ADDR          = 0x68;   // AD0 to GND
inline constexpr uint8_t  IMU_WHOAMI_6500   = 0x70;
inline constexpr uint8_t  IMU_WHOAMI_9250   = 0x71;
inline constexpr uint8_t  IMU_PWR_MGMT_1    = 0x01;   // wake, PLL clock
inline constexpr uint8_t  IMU_CONFIG        = 0x05;   // gyro DLPF ~10 Hz, internal 1 kHz
inline constexpr uint8_t  IMU_SMPLRT_DIV    = 39;     // 1 kHz / (1 + 39) = 25 Hz
inline constexpr uint8_t  IMU_GYRO_CONFIG   = 0x18;   // +-2000 dps
inline constexpr uint8_t  IMU_ACCEL_CONFIG  = 0x18;   // +-16 g
inline constexpr uint8_t  IMU_ACCEL_CONFIG2 = 0x05;   // accel DLPF ~10 Hz
inline constexpr uint8_t  IMU_INT_PIN_CFG   = 0x10;   // INT cleared on any read
inline constexpr uint8_t  IMU_INT_ENABLE    = 0x01;   // data-ready interrupt
inline constexpr float    ACC_LSB_PER_G     = 2048.0f;
inline constexpr float    GYRO_LSB_PER_DPS  = 16.4f;
inline constexpr uint32_t IMU_RESET_WAIT_MS = 100;    // after PWR_MGMT_1 reset

inline constexpr uint32_t SAMPLE_HZ         = 25;
inline constexpr uint32_t SAMPLE_PERIOD_MS  = 1000 / SAMPLE_HZ;   // 40 ms
// Window / stride come from the trained network (networks/FallDetectorESP32/
// fall_model.h: FALL_WINDOW, FALL_STEP); static_asserts in the model code keep
// these two in sync with it.
inline constexpr uint16_t RING_SAMPLES      = 100;    // 4 s circular buffer
inline constexpr uint16_t WINDOW_SAMPLES    = 80;     // 3.2 s model window
inline constexpr uint16_t INFER_STRIDE      = 5;      // 0.2 s between inferences
inline constexpr uint16_t ACTIVITY_SAMPLES  = 25;     // 1 s for activity_mg (std-dev of |a|)
inline constexpr uint32_t IMU_INT_TIMEOUT_MS = 250;   // no data-ready => re-init the IMU
inline constexpr uint32_t IMU_REINIT_BACKOFF_MS = 1000;
// Readings dropped after every IMU (re)start: the first ones are zeros and the
// 10 Hz filter is still settling. 0 g then 1 g looks exactly like free fall +
// impact, so a window holding them triggered a false fall right after power-on.
inline constexpr uint16_t IMU_SETTLE_SAMPLES = 25;   // 1 s

// Axis mapping sensor -> network input:
//   out[i] = AXIS_SIGN[i] * raw[AXIS_SRC[i]],  order ax ay az gx gy gz
// The fall network was trained on the LEFT wrist with every orientation, so the
// default (identity) works. Rules from the notebook, checked at compile time:
//   * the gyro uses the same mapping as the accelerometer (same x, y, z)
//   * an even number of sign flips (an odd number mirrors = a right-wrist device)
inline constexpr uint8_t AXIS_SRC[6]  = {0, 1, 2, 3, 4, 5};
inline constexpr int8_t  AXIS_SIGN[6] = {+1, +1, +1, +1, +1, +1};

// ------------------------------------------------------------------ decision rule
inline constexpr float    P_FALL_THRESHOLD   = 0.91f;  // notebook: FALL_THRESHOLD
inline constexpr uint8_t  CONSECUTIVE_HITS   = 2;      // notebook: FALL_CONSECUTIVE (0.2 s apart)
inline constexpr uint32_t REFRACTORY_MS      = 30000;  // brief: ignore detections 30 s after an event
inline constexpr uint32_t INFER_BUDGET_US    = 200000; // must fit in one stride (5 samples)
inline constexpr uint32_t INFER_TARGET_US    = 100000; // warn above this (~55 ms is normal: the ADC task preempts it)
inline constexpr int      EQ_TOLERANCE_LSB   = 1;      // equivalence test: int8 output vs Python
inline constexpr float    EQ_TOLERANCE_P     = 0.01f;  //   ... same for float-output models
// Fixed-point port of the native fall network vs the notebook's probabilities
inline constexpr float    NATIVE_TOLERANCE_P = 0.005f; // measured max 0.0023 on the test windows
inline constexpr float    NATIVE_REF_TOLERANCE_P = 0.001f; // the float reference itself (notebook check)

// Heuristic stand-in used until the trained model is delivered (MODEL_BACKEND_STUB)
namespace stub {
inline constexpr float IMPACT_G        = 2.5f;   // peak |a| in the window
inline constexpr float STILL_STD_G     = 0.10f;  // std-dev of |a| in the tail
inline constexpr uint16_t TAIL_SAMPLES = 12;     // last 0.48 s
inline constexpr float GRAVITY_TOL_G   = 0.35f;  // | mean|a| - 1 g | in the tail
}  // namespace stub

// ------------------------------------------------------------------ state machine
inline constexpr uint32_t CANCEL_WINDOW_MS    = 10000;
inline constexpr uint32_t BUTTON_DEBOUNCE_MS  = 30;
inline constexpr uint32_t LONG_PRESS_MS       = 3000;   // SOS in IDLE
inline constexpr uint32_t STREAM_BOOT_HOLD_MS = 1500;   // hold at power-on => STREAM mode

// ------------------------------------------------------------------ STREAM mode
inline constexpr uint8_t  STREAM_BATCH        = 10;     // samples per STREAM frame (<= 19)

// ------------------------------------------------------------------ pulse sensor
inline constexpr uint32_t PULSE_SAMPLE_HZ      = 100;
inline constexpr uint32_t PULSE_PERIOD_MS      = 1000 / PULSE_SAMPLE_HZ;
// Each pulse sample = mean of the 160 ADC readings of its 10 ms (audio/adc_stream):
// one full period of lamp flicker (100 Hz on 50 Hz mains), so the flicker cancels
// out. A single reading every 10 ms aliased it into a slow wave that looked like a pulse.
inline constexpr uint32_t WORN_WINDOW_MS       = 4000;  // AC amplitude window
inline constexpr uint8_t  WORN_BLOCKS          = 4;     // 4 x 1 s min/max blocks
inline constexpr uint16_t WORN_DC_MIN_MV       = 600;   // DC level band when on skin
inline constexpr uint16_t WORN_DC_MAX_MV       = 2700;
inline constexpr uint16_t WORN_AC_MIN_MV       = 20;    // pulse amplitude (p-p) when worn
inline constexpr uint16_t WORN_AC_MAX_MV       = 3200;  // amplified module: a finger gives 1.4-2.9 V p-p (measured)
inline constexpr float    PULSE_DC_ALPHA       = 0.01f; // DC tracker (tau ~1 s at 100 Hz)
inline constexpr float    PULSE_LP_ALPHA       = 0.30f; // smoothing (~5 Hz)
inline constexpr float    BEAT_THRESHOLD_FRAC  = 0.50f; // of the half p-p amplitude
inline constexpr uint32_t BEAT_REFRACTORY_MS   = 300;   // => max 200 bpm
inline constexpr uint8_t  BPM_MIN              = 40;
inline constexpr uint8_t  BPM_MAX              = 200;
inline constexpr uint8_t  BPM_AVG_BEATS        = 5;     // median of the last N intervals
inline constexpr uint32_t BPM_STALE_MS         = 2500;  // no beat for this long => bpm 0
inline constexpr uint16_t BPM_MAX_ACTIVITY_MG  = 50;    // compute bpm only when the hand is still

// ------------------------------------------------------------------ microphone + scream (KY-038)
// One continuous ADC stream (DMA, exact timing) reads both analog sensors:
//   pattern  mic, mic, mic, pulse  at 64 kHz
//   mic   48 kHz, every 3 readings averaged -> 16 kHz audio for the scream network
//   pulse 16 kHz, 160 readings averaged -> one 100 Hz pulse sample (flicker-free)
inline constexpr int      PIN_MIC           = 1;      // KY-038 AO (ADC1). DO is not needed: the
                                                      // network has its own loudness gate
inline constexpr bool     SCREAM_ENABLED    = true;   // false: mic ignored, pulse still read
inline constexpr uint32_t ADC_STREAM_HZ     = 64000;  // conversions per second, all channels
inline constexpr uint8_t  MIC_OVERSAMPLE    = 3;      // mic readings per audio sample
inline constexpr uint32_t PULSE_AVG_READS   = 160;    // pulse readings per 10 ms sample
static_assert(ADC_STREAM_HZ * MIC_OVERSAMPLE / (MIC_OVERSAMPLE + 1) / MIC_OVERSAMPLE == 16000,
              "the scream network needs exactly 16 kHz audio");
static_assert(ADC_STREAM_HZ / (MIC_OVERSAMPLE + 1) / PULSE_AVG_READS == PULSE_SAMPLE_HZ, "100 Hz pulse");
// Mic input range. 12 dB = 0..~2.5 V: safe whatever the KY-038 screw is set to.
// Calibration: if the AO resting level is below ~0.6 V, 0 dB (0..~0.75 V) gives
// ~3x finer steps on a weak electret signal.
inline constexpr uint8_t  MIC_ADC_ATTEN_DB  = 12;     // 0, 6 or 12
// (sum of 3 readings - DC) x MIC_GAIN -> 16-bit audio. The network normalises
// loudness itself; the gain only decides what counts as "loud enough to analyse"
// (SCREAM_MIN_RMS of the notebook = 1 % of full scale). Watch "mic=" in [STATUS].
inline constexpr int32_t  MIC_GAIN          = 5;
inline constexpr bool     SCREAM_LOG_WINDOWS = true;  // "[SCREAM] p=0.93 level=0.051" for every loud window
// The bracelet's own beeps (2.7 kHz, next to the mic) look like a scream to the
// network: a window during which the buzzer sounded (or ended < guard ago) is not analysed.
inline constexpr uint32_t SCREAM_BUZZER_GUARD_MS = 200;
// Levels: scream alone = R1 info (sent at once, no cancel window, no beeping);
// a scream up to this long before a fall (or during its cancel window) makes the fall R3.
inline constexpr uint32_t SCREAM_WITH_FALL_MS = 10000;

// ------------------------------------------------------------------ LED patterns (GPIO10)
// {on_ms, off_ms} steps; see blink_pattern.h
inline constexpr BlinkStep LED_IDLE_STEPS[]         = {{60, 2940}};                  // 1 short pulse / 3 s
inline constexpr BlinkStep LED_CENTRAL_LOST_STEPS[] = {{80, 170}, {80, 1670}};       // 2 pulses / 2 s
inline constexpr BlinkStep LED_CANCEL_WINDOW_STEPS[] = {{125, 125}};                 // 4 Hz
inline constexpr BlinkStep LED_CANCEL_CONFIRM_STEPS[] = {{150, 150}, {150, 300}};    // 2 pulses, once
inline constexpr BlinkStep LED_ALERT_SENT_STEPS[]   = {{500, 500}};                  // 1 Hz
inline constexpr BlinkStep LED_SUPERVISOR_STEPS[]   = {{400, 200}, {400, 200}, {400, 1200}}; // 3 long, repeat
inline constexpr BlinkStep LED_STREAM_STEPS[]       = {{60, 120}, {60, 760}};        // 2 fast pulses / 1 s
inline constexpr BlinkStep LED_BOOT_STEPS[]         = {{40, 60}, {40, 60}, {40, 60}};// boot blip, once
inline constexpr BlinkStep LED_FAULT_STEPS[]        = {{1000, 200}};                 // IMU / model fault

inline constexpr BlinkPattern LED_IDLE           = make_pattern(LED_IDLE_STEPS, true);
inline constexpr BlinkPattern LED_CENTRAL_LOST   = make_pattern(LED_CENTRAL_LOST_STEPS, true);
inline constexpr BlinkPattern LED_CANCEL_WINDOW  = make_pattern(LED_CANCEL_WINDOW_STEPS, true);
inline constexpr BlinkPattern LED_CANCEL_CONFIRM = make_pattern(LED_CANCEL_CONFIRM_STEPS, false);
inline constexpr BlinkPattern LED_ALERT_SENT     = make_pattern(LED_ALERT_SENT_STEPS, true);
inline constexpr BlinkPattern LED_ALERT_ACKED    = constant_pattern(true);
inline constexpr BlinkPattern LED_SUPERVISOR     = make_pattern(LED_SUPERVISOR_STEPS, true);
inline constexpr BlinkPattern LED_STREAM         = make_pattern(LED_STREAM_STEPS, true);
inline constexpr BlinkPattern LED_BOOT           = make_pattern(LED_BOOT_STEPS, false);
inline constexpr BlinkPattern LED_FAULT          = make_pattern(LED_FAULT_STEPS, true);

// ------------------------------------------------------------------ buzzer (GPIO20)
// BUZZER_TONE_HZ > 0: square wave from the LEDC (works with passive piezos AND
// active buzzers). Set it to 0 to drive the pin plain HIGH: cleaner sound for
// an active (self-oscillating) buzzer, silent for a passive one.
// A magnetic buzzer over ~20 mA needs a transistor, not a bare GPIO.
inline constexpr bool     BUZZER_ENABLED  = true;
inline constexpr uint32_t BUZZER_TONE_HZ  = 2700;
inline constexpr uint8_t  BUZZER_DUTY_BITS = 8;        // LEDC resolution, 50 % duty

// Steady patterns per state (STREAM, IDLE, central lost: silent)
inline constexpr BlinkStep BUZ_CANCEL_WINDOW_STEPS[] = {{100, 400}};               // 2 Hz: "press to cancel"
inline constexpr BlinkStep BUZ_ALERT_SENT_STEPS[]    = {{250, 750}};               // 1 Hz while FALL / SOS is sent
inline constexpr BlinkStep BUZ_LOCATOR_STEPS[]       = {{100, 4900}};              // chirp / 5 s until resolved
// One-shot cues
inline constexpr BlinkStep BUZ_BOOT_STEPS[]          = {{40, 0}};
inline constexpr BlinkStep BUZ_ALARM_START_STEPS[]   = {{600, 200}};              // fall detected or SOS pressed
inline constexpr BlinkStep BUZ_CANCEL_CONFIRM_STEPS[] = {{60, 100}, {60, 0}};      // cancelled
inline constexpr BlinkStep BUZ_ACKED_STEPS[]         = {{80, 80}, {80, 0}};        // help notified
inline constexpr BlinkStep BUZ_SUPERVISOR_STEPS[]    = {{300, 150}, {300, 150}, {300, 0}}; // supervisor coming
inline constexpr BlinkStep BUZ_RESOLVED_STEPS[]      = {{400, 0}};                 // alarm closed

inline constexpr BlinkPattern BUZ_OFF            = constant_pattern(false);
inline constexpr BlinkPattern BUZ_CANCEL_WINDOW  = make_pattern(BUZ_CANCEL_WINDOW_STEPS, true);
inline constexpr BlinkPattern BUZ_ALERT_SENT     = make_pattern(BUZ_ALERT_SENT_STEPS, true);
inline constexpr BlinkPattern BUZ_LOCATOR        = make_pattern(BUZ_LOCATOR_STEPS, true);
inline constexpr BlinkPattern BUZ_BOOT           = make_pattern(BUZ_BOOT_STEPS, false);
inline constexpr BlinkPattern BUZ_ALARM_START    = make_pattern(BUZ_ALARM_START_STEPS, false);
inline constexpr BlinkPattern BUZ_CANCEL_CONFIRM = make_pattern(BUZ_CANCEL_CONFIRM_STEPS, false);
inline constexpr BlinkPattern BUZ_ACKED          = make_pattern(BUZ_ACKED_STEPS, false);
inline constexpr BlinkPattern BUZ_SUPERVISOR     = make_pattern(BUZ_SUPERVISOR_STEPS, false);
inline constexpr BlinkPattern BUZ_RESOLVED       = make_pattern(BUZ_RESOLVED_STEPS, false);

// ------------------------------------------------------------------ FreeRTOS tasks
// Single core RISC-V @160 MHz: keep tasks short and never block on I/O.
inline constexpr uint32_t PRIO_IMU   = 5;   // high
inline constexpr uint32_t PRIO_INFER = 3;   // medium
inline constexpr uint32_t PRIO_COMM  = 3;   // medium
inline constexpr uint32_t PRIO_ADC    = 4;  // above infer/comm: the ADC DMA pool must be emptied every few ms
inline constexpr uint32_t PRIO_SENSE  = 2;   // low
inline constexpr uint32_t PRIO_SCREAM = 1;   // lowest: the scream network gets what is left, never delays a fall
inline constexpr uint32_t STACK_IMU   = 3072;
inline constexpr uint32_t STACK_INFER = 8192;   // TFLM interpreter + preprocessing
inline constexpr uint32_t STACK_COMM  = 4096;
inline constexpr uint32_t STACK_SENSE = 4096;
inline constexpr uint32_t STACK_ADC    = 4096;
inline constexpr uint32_t STACK_SCREAM = 4096;
inline constexpr uint32_t COMM_TICK_MS = 10;
inline constexpr uint32_t SENSE_TICK_MS = 10;   // button, state machine, LED, buzzer
inline constexpr uint32_t COMM_STATS_PERIOD_MS = 30000; // radio / QoS counters on Serial
// Radio output power, units of 0.25 dBm. Many ESP32-C3 SuperMini boards transmit
// badly at full power (antenna / regulator): the bracelet then HEARS the central
// but the central never hears it. 8.5 dBm fixes that and still covers a small store.
inline constexpr int8_t   TX_POWER_QDBM        = 34;    // 8.5 dBm
// "[STATUS] ..." line every heartbeat (1 s), only while a PC is on the USB port
inline constexpr bool     PRINT_STATUS_ON_USB  = true;
inline constexpr uint32_t INFER_STATS_EVERY = 20;      // INFO line every N inferences
inline constexpr uint8_t  RX_QUEUE_LEN  = 12;
inline constexpr uint8_t  TX_QUEUE_LEN  = 8;
inline constexpr uint8_t  FSM_QUEUE_LEN = 8;

}  // namespace tag
}  // namespace cfg
