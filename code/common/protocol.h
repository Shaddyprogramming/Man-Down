// =============================================================================
//  protocol.h  -  Man-down demo: ESP-NOW wire protocol (shared by all boards)
// -----------------------------------------------------------------------------
//  12-byte header + payload, max 250 B per frame (ESP8266 limit, ESP-NOW v1).
//  MQTT-like semantics without IP: topic = message type, QoS 1, Last Will,
//  retained state.  All multi-byte fields are little-endian and every struct
//  is packed.
//
//  RULE: never cast a receive buffer to a struct pointer.  On ESP8266 an
//  unaligned 32-bit access throws an exception.  Always memcpy into a local
//  (use proto::parse_header() / proto::read_payload()).  Same code everywhere.
//
//  This header must stay platform-neutral (compiled for ESP32-C3, ESP32 and
//  ESP8266, and on the host for unit tests).
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace proto {

// ---------------------------------------------------------------- constants
constexpr uint8_t  MAGIC        = 0xA5;
constexpr uint8_t  VERSION      = 1;
constexpr size_t   HEADER_SIZE  = 12;
constexpr size_t   MAX_FRAME    = 250;
constexpr size_t   MAX_PAYLOAD  = MAX_FRAME - HEADER_SIZE;   // 238

// Node ids (fixed by the brief, + zone anchors)
enum NodeId : uint8_t {
    NODE_NONE        = 0,
    NODE_TAG         = 1,     // bracelet (more tags would be 2, 3, ...)
    NODE_CENTRAL     = 10,
    NODE_RECEIVER    = 20,
    NODE_ANCHOR_BASE = 30,    // zone anchors 30..39 (ids listed in cfg_zones.h)
    NODE_BROADCAST   = 0xFF,  // dst of broadcast frames (BEACON)
};

// Header flags
enum HeaderFlag : uint8_t {
    FLAG_ACK_REQ    = 0x01,   // QoS 1: receiver must answer with ACK
    FLAG_RETAINED   = 0x02,   // replay of retained state (after HELLO / node back)
    FLAG_RETRANSMIT = 0x04,   // this frame is a QoS 1 retransmission
};

// Message types ("topics")
enum MsgType : uint8_t {
    MSG_HB_TAG     = 0x01,   // tag -> central, 1 Hz, QoS 0
    MSG_FALL       = 0x02,   // tag -> central, QoS 1, persistent
    MSG_CANCEL     = 0x03,   // tag -> central, QoS 1
    MSG_SOS        = 0x04,   // tag -> central, QoS 1, persistent
    MSG_IMU_FRAG   = 0x05,   // tag -> central, QoS 0
    MSG_STREAM     = 0x06,   // tag -> central, QoS 0 (data collection mode)
    MSG_SCREAM     = 0x07,   // tag -> central, QoS 1, persistent (scream heard by the bracelet)
    MSG_ACK        = 0x10,   // anyone -> sender
    MSG_HB_CENTRAL = 0x11,   // central -> tag & receiver, 1 Hz, QoS 0
    MSG_HB_RX      = 0x12,   // receiver -> central, 1 Hz, QoS 0
    MSG_ALARM      = 0x20,   // central -> receiver, QoS 1, persistent
    MSG_ALARM_ACK  = 0x21,   // receiver -> central, QoS 1
    MSG_NOTIFY     = 0x22,   // central -> tag, QoS 1
    MSG_STATE      = 0x30,   // central -> receiver, QoS 1, retained
    MSG_HELLO      = 0x31,   // tag / receiver -> central at boot, QoS 1
    MSG_BEACON     = 0x40,   // anchor -> broadcast, 2 Hz, QoS 0 (zone localisation)
};

// Zone ids (cfg_zones.h). 0 = unknown: frames from older firmware, which lack
// the zone byte, are zero-filled by read_payload() and read as unknown.
constexpr uint8_t ZONE_UNKNOWN = 0;

// Risk levels (central decides, receiver displays)
enum RiskLevel : uint8_t {
    R0_NORMAL   = 0,
    R1_INFO     = 1,
    R2_WARNING  = 2,
    R3_CRITICAL = 3,
};

// Bracelet state machine (sent in HB_TAG.state)
enum TagState : uint8_t {
    TAG_IDLE          = 0,
    TAG_CANCEL_WINDOW = 1,
    TAG_ALERT_SENT    = 2,
    TAG_ALERT_ACKED   = 3,
    TAG_STREAM        = 4,
};

// HELLO.role
enum NodeRole : uint8_t {
    ROLE_TAG      = 1,
    ROLE_RECEIVER = 2,
};

// ALARM.reason : low nibble = cause, high bits = modifiers.
//   The brief keeps ALARM at a fixed layout and asks for an "escalation flag";
//   we carry it (and two more display hints) in the reason byte.
enum AlarmReason : uint8_t {
    REASON_NONE     = 0,
    REASON_FALL     = 1,     // FALL received, person moves   -> "Cadere"
    REASON_IMMOBILE = 2,     // FALL + 15 s immobility         -> "Imobil"
    REASON_SOS      = 3,     // long press on bracelet         -> "SOS"
    REASON_TAG_LOST = 4,     // tag lost after fall / in alarm -> "Semnal pierdut"
    REASON_SCREAM   = 5,     // scream (alone: R2; during a fall event: R3) -> "Tipat"
    REASON_CAUSE_MASK = 0x0F,

    REASON_FLAG_NOT_WORN  = 0x20,  // worn = 0 at FALL ("bratara cazuta?")
    REASON_FLAG_ACKED     = 0x40,  // supervisor pressed "vin" (retained display)
    REASON_FLAG_ESCALATED = 0x80,  // no ALARM_ACK within escalation timeout
};

// ALARM_ACK.action
enum AckAction : uint8_t {
    ACTION_COMING   = 1,   // "vin"
    ACTION_RESOLVED = 2,   // "rezolvat"
};

// NOTIFY.status
enum NotifyStatus : uint8_t {
    NOTIFY_ANNOUNCED   = 1,  // receiver got the alarm
    NOTIFY_SUPERVISOR  = 2,  // supervisor is coming
    NOTIFY_RESOLVED    = 3,  // event closed
};

// IMU raw sample: ax ay az gx gy gz (sensor LSB, not remapped)
constexpr uint8_t IMU_AXES          = 6;
constexpr uint8_t IMU_MAX_PER_FRAME = 19;   // 12 + 5 + 19*12 = 245 B

// ---------------------------------------------------------------- header
typedef struct __attribute__((packed)) {
    uint8_t  magic;   // 0xA5
    uint8_t  ver;     // 1
    uint8_t  type;    // MsgType
    uint8_t  src;     // sender node id
    uint8_t  dst;     // destination node id
    uint8_t  flags;   // HeaderFlag bits
    uint16_t seq;     // per-sender counter
    uint32_t t_ms;    // millis() at sender when the frame was first built
} MsgHeader;

// ---------------------------------------------------------------- payloads
typedef struct __attribute__((packed)) {
    uint8_t  state;        // TagState
    uint8_t  worn;         // 0/1
    uint8_t  bpm;          // 0 = invalid
    uint16_t activity_mg;  // std-dev of |a| over the last second, mg
    uint8_t  zone;         // current zone (ZONE_UNKNOWN = 0)            [added]
} PayloadHbTag;

typedef struct __attribute__((packed)) {
    uint16_t event_id;
    uint8_t  p_fall;       // 0..255
    uint16_t peak_mg;
    uint8_t  worn;
    uint8_t  zone;         // zone BEFORE the impact, frozen at detection   [added]
} PayloadFall;

typedef struct __attribute__((packed)) {
    uint16_t event_id;
    uint16_t delay_ms;     // time from detection to cancel
} PayloadCancel;

typedef struct __attribute__((packed)) {
    uint16_t event_id;     // a new event, or the open fall event it confirms
    uint8_t  p_scream;     // 0..255
    uint8_t  zone;
} PayloadScream;

typedef struct __attribute__((packed)) {
    uint16_t event_id;
    uint8_t  zone;         // zone when the button was pressed            [added]
} PayloadSos;

typedef struct __attribute__((packed)) {
    uint16_t event_id;     // 0 for STREAM
    uint8_t  frag_idx;     // STREAM: rolling 8-bit frame counter
    uint8_t  frag_cnt;     // STREAM: 0
    uint8_t  n;            // samples in this frame (<= 19)
    int16_t  s[IMU_MAX_PER_FRAME][IMU_AXES];
} PayloadImuFrag;          // variable length on air: 5 + n*12

constexpr size_t IMU_FRAG_FIXED = 5;   // bytes before the sample array

typedef struct __attribute__((packed)) {
    uint16_t acked_seq;
    uint8_t  acked_type;
} PayloadAck;

typedef struct __attribute__((packed)) {
    uint8_t tag_online;
    uint8_t rx_online;
} PayloadHbCentral;

constexpr size_t NAME_LEN = 12;   // not necessarily NUL-terminated on air
constexpr size_t ZONE_LEN = 12;

typedef struct __attribute__((packed)) {
    uint8_t  tag_id;
    uint16_t event_id;
    uint8_t  level;        // RiskLevel
    uint8_t  reason;       // AlarmReason (+ flags)
    uint16_t age_s;        // seconds since event start
    char     name[NAME_LEN];
    char     zone[ZONE_LEN];
} PayloadAlarm;

typedef struct __attribute__((packed)) {
    uint16_t event_id;
    uint8_t  action;       // AckAction
} PayloadAlarmAck;

typedef struct __attribute__((packed)) {
    uint16_t event_id;
    uint8_t  status;       // NotifyStatus
} PayloadNotify;

typedef struct __attribute__((packed)) {
    uint8_t  tag_id;
    uint8_t  online;
    uint8_t  level;
    uint16_t active_event; // 0 = none
    uint16_t last_seen_s;
} PayloadState;

typedef struct __attribute__((packed)) {
    uint8_t role;          // NodeRole
} PayloadHello;

typedef struct __attribute__((packed)) {
    uint8_t anchor_id;     // = header src
    uint8_t zone;          // zone the anchor stands in (informative; the
                           // bracelet uses its own cfg_zones.h mapping)
} PayloadBeacon;

// Payload sizes of the original protocol: still the minimum accepted, so a
// frame from firmware without the zone byte is not rejected.
constexpr size_t HB_TAG_MIN_LEN = 5;
constexpr size_t FALL_MIN_LEN   = 6;
constexpr size_t SOS_MIN_LEN    = 2;

// ---------------------------------------------------------------- size checks
static_assert(sizeof(MsgHeader)        == 12,  "header must be 12 B");
static_assert(sizeof(PayloadHbTag)     == 6,   "HB_TAG");
static_assert(sizeof(PayloadFall)      == 7,   "FALL");
static_assert(sizeof(PayloadCancel)    == 4,   "CANCEL");
static_assert(sizeof(PayloadSos)       == 3,   "SOS");
static_assert(sizeof(PayloadScream)    == 4,   "SCREAM");
static_assert(sizeof(PayloadImuFrag)   == 5 + 19 * 12, "IMU_FRAG");
static_assert(HEADER_SIZE + sizeof(PayloadImuFrag) == 245, "IMU_FRAG frame");
static_assert(sizeof(PayloadAck)       == 3,   "ACK");
static_assert(sizeof(PayloadHbCentral) == 2,   "HB_CENTRAL");
static_assert(sizeof(PayloadAlarm)     == 31,  "ALARM");
static_assert(sizeof(PayloadAlarmAck)  == 3,   "ALARM_ACK");
static_assert(sizeof(PayloadNotify)    == 3,   "NOTIFY");
static_assert(sizeof(PayloadState)     == 7,   "STATE");
static_assert(sizeof(PayloadHello)     == 1,   "HELLO");
static_assert(sizeof(PayloadBeacon)    == 2,   "BEACON");

// ---------------------------------------------------------------- helpers

// Messages that are never dropped: after the fast retries they keep being
// re-sent every slow period until ACK or until the event is closed.
inline bool is_persistent(uint8_t type) {
    return type == MSG_FALL || type == MSG_SOS || type == MSG_SCREAM || type == MSG_ALARM;
}

// Minimum payload length accepted for a type (-1 = unknown type).
inline int min_payload_len(uint8_t type) {
    switch (type) {
        case MSG_HB_TAG:     return HB_TAG_MIN_LEN;
        case MSG_FALL:       return FALL_MIN_LEN;
        case MSG_CANCEL:     return sizeof(PayloadCancel);
        case MSG_SOS:        return SOS_MIN_LEN;
        case MSG_SCREAM:     return sizeof(PayloadScream);
        case MSG_IMU_FRAG:   return IMU_FRAG_FIXED;
        case MSG_STREAM:     return IMU_FRAG_FIXED;
        case MSG_ACK:        return sizeof(PayloadAck);
        case MSG_HB_CENTRAL: return sizeof(PayloadHbCentral);
        case MSG_HB_RX:      return 0;
        case MSG_ALARM:      return sizeof(PayloadAlarm);
        case MSG_ALARM_ACK:  return sizeof(PayloadAlarmAck);
        case MSG_NOTIFY:     return sizeof(PayloadNotify);
        case MSG_STATE:      return sizeof(PayloadState);
        case MSG_HELLO:      return sizeof(PayloadHello);
        case MSG_BEACON:     return sizeof(PayloadBeacon);
        default:             return -1;
    }
}

inline const char* type_name(uint8_t type) {
    switch (type) {
        case MSG_HB_TAG:     return "HB_TAG";
        case MSG_FALL:       return "FALL";
        case MSG_CANCEL:     return "CANCEL";
        case MSG_SOS:        return "SOS";
        case MSG_SCREAM:     return "SCREAM";
        case MSG_IMU_FRAG:   return "IMU_FRAG";
        case MSG_STREAM:     return "STREAM";
        case MSG_ACK:        return "ACK";
        case MSG_HB_CENTRAL: return "HB_CENTRAL";
        case MSG_HB_RX:      return "HB_RX";
        case MSG_ALARM:      return "ALARM";
        case MSG_ALARM_ACK:  return "ALARM_ACK";
        case MSG_NOTIFY:     return "NOTIFY";
        case MSG_STATE:      return "STATE";
        case MSG_HELLO:      return "HELLO";
        case MSG_BEACON:     return "BEACON";
        default:             return "?";
    }
}

// Write header + payload into buf. Returns total length, 0 on overflow.
inline size_t build_frame(uint8_t* buf, size_t buf_size, const MsgHeader& h,
                          const void* payload, size_t payload_len) {
    if (payload_len > MAX_PAYLOAD || HEADER_SIZE + payload_len > buf_size) return 0;
    memcpy(buf, &h, HEADER_SIZE);
    if (payload_len && payload) memcpy(buf + HEADER_SIZE, payload, payload_len);
    return HEADER_SIZE + payload_len;
}

enum ParseResult : uint8_t {
    PARSE_OK = 0,
    PARSE_TOO_SHORT,
    PARSE_BAD_MAGIC,
    PARSE_BAD_VERSION,
    PARSE_UNKNOWN_TYPE,
    PARSE_BAD_LENGTH,
};

// Copy the header out of a raw frame (memcpy, never a cast) and validate it.
inline ParseResult parse_header(const uint8_t* buf, size_t len, MsgHeader& out) {
    if (len < HEADER_SIZE || len > MAX_FRAME) return PARSE_TOO_SHORT;
    memcpy(&out, buf, HEADER_SIZE);
    if (out.magic != MAGIC) return PARSE_BAD_MAGIC;
    if (out.ver != VERSION) return PARSE_BAD_VERSION;
    const int need = min_payload_len(out.type);
    if (need < 0) return PARSE_UNKNOWN_TYPE;
    if (len - HEADER_SIZE < (size_t)need) return PARSE_BAD_LENGTH;
    if (out.type == MSG_IMU_FRAG || out.type == MSG_STREAM) {
        const uint8_t n = buf[HEADER_SIZE + 4];
        if (n > IMU_MAX_PER_FRAME) return PARSE_BAD_LENGTH;
        if (len - HEADER_SIZE < IMU_FRAG_FIXED + (size_t)n * IMU_AXES * 2) return PARSE_BAD_LENGTH;
    }
    return PARSE_OK;
}

// Copy a fixed-size payload out of a validated frame. Short payloads are
// zero-filled (forward compatible), long ones truncated.
template <typename T>
inline void read_payload(const uint8_t* frame, size_t frame_len, T& out) {
    memset(&out, 0, sizeof(T));
    const size_t avail = frame_len > HEADER_SIZE ? frame_len - HEADER_SIZE : 0;
    memcpy(&out, frame + HEADER_SIZE, avail < sizeof(T) ? avail : sizeof(T));
}

// Fixed-width string copy for name/zone (pads with NUL, may fill all bytes).
inline void put_fixed_str(char* dst, size_t dst_len, const char* src) {
    memset(dst, 0, dst_len);
    if (!src) return;
    size_t n = strlen(src);
    if (n > dst_len) n = dst_len;
    memcpy(dst, src, n);
}

// Read a fixed-width string into a NUL-terminated buffer of dst_len+1.
inline void get_fixed_str(char* dst, const char* src, size_t src_len) {
    size_t n = 0;
    while (n < src_len && src[n] != '\0') ++n;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

// Payload length on air for IMU_FRAG / STREAM with n samples
inline size_t imu_payload_len(uint8_t n) {
    return IMU_FRAG_FIXED + (size_t)n * IMU_AXES * sizeof(int16_t);
}

}  // namespace proto
