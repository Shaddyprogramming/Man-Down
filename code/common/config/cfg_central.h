// =============================================================================
//  cfg_central.h  -  Central (ESP32 DevKit, WROOM-32)
//  (included through config.h only)
// -----------------------------------------------------------------------------
//  Avoid GPIO6-11 (flash) and GPIO0, 12, 15 (boot strapping).
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../blink_pattern.h"

namespace cfg {
namespace central {

// ------------------------------------------------------------------ pins
inline constexpr int PIN_SD_CS   = 5;
inline constexpr int PIN_SD_SCK  = 18;
inline constexpr int PIN_SD_MOSI = 23;
inline constexpr int PIN_SD_MISO = 19;
inline constexpr int PIN_LED     = 2;    // on-board status LED, active HIGH

// ------------------------------------------------------------------ serial (laptop)
inline constexpr uint32_t SERIAL_BAUD = 921600;   // CSV lines for the live plot

// ------------------------------------------------------------------ risk engine
inline constexpr uint32_t IMMOBILITY_WINDOW_MS   = 15000; // after FALL
inline constexpr uint16_t IMMOBILITY_MAX_MG      = 30;    // activity_mg below => still
inline constexpr uint8_t  IMMOBILITY_MIN_HB      = 5;     // need at least this many HBs to decide
inline constexpr uint32_t ESCALATION_MS          = 30000; // no ALARM_ACK(vin) => escalate (R2/R3 only)
inline constexpr uint32_t SCREAM_INFO_MS         = 60000; // a scream alone (R1 info) is shown this long, then closes
inline constexpr uint32_t LOST_AFTER_FALL_MS     = 60000; // tag lost within => R3
inline constexpr uint32_t RISK_TICK_MS           = 100;

// ------------------------------------------------------------------ SD log
inline constexpr uint32_t SD_SPI_HZ              = 20000000;
inline constexpr uint32_t SD_RETRY_MS            = 5000;  // remount attempt period
inline constexpr uint32_t STREAM_FLUSH_MS        = 2000;
inline constexpr uint32_t STREAM_NEW_FILE_GAP_MS = 5000;  // stream pause => next s_<n>.csv
inline constexpr uint32_t IMU_ASSEMBLY_TIMEOUT_MS = 4000; // wait for all IMU_FRAG of an event
inline constexpr uint8_t  IMU_ASSEMBLY_SLOTS     = 2;     // events assembled concurrently
inline constexpr const char* EVENTS_FILE         = "/events.csv";
inline constexpr const char* IMU_DIR             = "/imu";
inline constexpr const char* STREAM_DIR          = "/stream";

// ------------------------------------------------------------------ Task WDT
inline constexpr uint32_t TWDT_TIMEOUT_MS        = 5000;  // panic + reset

// ------------------------------------------------------------------ status LED (GPIO2)
inline constexpr BlinkStep LED_OK_STEPS[]    = {{100, 1900}};   // slow blink = OK
inline constexpr BlinkStep LED_FAULT_STEPS[] = {{100, 100}};    // fast = node lost or SD error
inline constexpr BlinkPattern LED_OK    = make_pattern(LED_OK_STEPS, true);
inline constexpr BlinkPattern LED_FAULT = make_pattern(LED_FAULT_STEPS, true);

// ------------------------------------------------------------------ tasks
inline constexpr int      CORE_BROKER  = 0;
inline constexpr int      CORE_RISK    = 1;
inline constexpr int      CORE_LOG     = 1;
inline constexpr uint32_t PRIO_BROKER  = 5;   // high
inline constexpr uint32_t PRIO_RISK    = 3;   // medium
inline constexpr uint32_t PRIO_LOG     = 2;   // low
inline constexpr uint32_t STACK_BROKER = 6144;
inline constexpr uint32_t STACK_RISK   = 4096;
inline constexpr uint32_t STACK_LOG    = 8192;   // SD + FATFS
inline constexpr uint32_t BROKER_TICK_MS = 10;
inline constexpr uint8_t  RX_QUEUE_LEN   = 24;
inline constexpr uint8_t  TX_QUEUE_LEN   = 16;
inline constexpr uint8_t  RISK_QUEUE_LEN = 24;
inline constexpr uint8_t  LOG_QUEUE_LEN  = 48;
inline constexpr uint32_t LOG_WAIT_MS    = 200;
inline constexpr uint32_t QUEUE_POST_WAIT_MS = 5;    // inter-task posts never block longer
inline constexpr uint32_t STATS_PERIOD_MS = 30000;   // radio / QoS counters on Serial

// ------------------------------------------------------------------ debug console
inline constexpr uint16_t SIM_EVENT_ID_BASE = 60000;   // "sim fall" event ids start here
inline constexpr size_t   CONSOLE_LINE_MAX  = 64;
inline constexpr uint32_t CONSOLE_POLL_MS   = 20;

// ------------------------------------------------------------------ persistence (NVS)
// Active events are mirrored to NVS so a watchdog reset does not lose an alarm.
inline constexpr const char* NVS_NAMESPACE = "mandown";

}  // namespace central
}  // namespace cfg
