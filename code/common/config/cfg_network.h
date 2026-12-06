// =============================================================================
//  cfg_network.h  -  Radio, MAC addresses, QoS 1 and Last Will timing
//  (included through config.h only)
// =============================================================================
#pragma once

#include <stdint.h>

namespace cfg {

// ------------------------------------------------------------------ radio
// Fixed channel on all boards, WIFI_STA, never associated to an AP.
inline constexpr uint8_t WIFI_CHANNEL = 1;

// ------------------------------------------------------------------ MACs
// Fill these from tools/mac_print (prints a ready-to-paste line).
// Placeholders use the locally-administered prefix 02:..; every board checks
// its own MAC at boot and prints a loud warning when it does not match.
// Tag MACs live in cfg_roster.h (one per bracelet).
// Current setup (no ESP32 central): the ESP8266 built as receptor_central is
// the central, so ITS MAC goes in MAC_CENTRAL; MAC_RECEIVER is then unused.
inline constexpr uint8_t MAC_CENTRAL[6]  = {0x50, 0x02, 0x91, 0xD9, 0xEE, 0x8F};   // ESP8266 central 50:02:91:d9:ee:8f
inline constexpr uint8_t MAC_RECEIVER[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x14};

// ------------------------------------------------------------------ QoS 1
namespace qos {
inline constexpr uint32_t RETRY_MS          = 200;   // fast retransmit period
inline constexpr uint8_t  MAX_FAST_RETRIES  = 10;    // retransmissions before slow mode / give up
inline constexpr uint32_t SLOW_RETRY_MS     = 2000;  // FALL / SOS / ALARM after the fast retries
inline constexpr uint8_t  OUTBOX_PER_PEER   = 8;     // pending QoS 1 frames per peer
inline constexpr uint8_t  DEDUP_DEPTH       = 16;    // last seq values remembered per source
// Peers per QoS engine. Bracelet and receiver talk only to the central (1);
// the central needs NUM_TAGS + 1. Set per board with -DQOS_MAX_PEERS=<n>
// in platformio.ini (saves ~2 KB RAM per unused peer on the ESP8266).
#ifndef QOS_MAX_PEERS
#define QOS_MAX_PEERS 4
#endif
inline constexpr uint8_t  MAX_PEERS         = QOS_MAX_PEERS;
// A fresh (non-retransmitted) frame whose t_ms is this much older than the
// last fresh one means the sender rebooted: forget its dedup history.
inline constexpr uint32_t REBOOT_DETECT_MS  = 2000;
}  // namespace qos

// ------------------------------------------------------------------ radio driver
namespace radio {
inline constexpr int      NO_MEM_RETRIES = 3;   // esp_now_send() queue full: retry
inline constexpr uint32_t NO_MEM_WAIT_MS = 2;   //   ... after this pause
}  // namespace radio

// ------------------------------------------------------------------ Last Will
namespace link {
inline constexpr uint32_t HB_PERIOD_MS   = 1000;  // every node
inline constexpr uint32_t NODE_LOST_MS   = 5000;  // silence => node lost
inline constexpr uint32_t LIVENESS_CHECK_MS = 100;
}  // namespace link

}  // namespace cfg
