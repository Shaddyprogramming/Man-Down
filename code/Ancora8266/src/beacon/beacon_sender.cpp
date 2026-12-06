// =============================================================================
//  beacon_sender.cpp
// =============================================================================
#include "beacon_sender.h"

#include "log.h"
#include "protocol.h"
#include "radio/beacon_radio.h"

namespace beacon_sender {

using namespace proto;
namespace cz = cfg::zone;
static const char* MOD = "BEACON";

static cfg::AnchorInfo s_self{};
static uint16_t s_seq = 0;
static uint32_t s_next = 0;
static uint32_t s_sent = 0;

static uint32_t next_delay() {
    const uint32_t j = cz::BEACON_JITTER_MS;
    return cz::BEACON_PERIOD_MS - j / 2 + (j ? beacon_radio::random_u32() % (j + 1) : 0);
}

void begin(const cfg::AnchorInfo& self, uint32_t now) {
    s_self = self;
    s_seq = (uint16_t)beacon_radio::random_u32();
    s_next = now + beacon_radio::random_u32() % cz::BEACON_PERIOD_MS;   // spread the first one too
    LOGI(MOD, "A%u, zone %u, every %lu ms +/- %lu ms", self.id, self.zone, (unsigned long)cz::BEACON_PERIOD_MS,
         (unsigned long)(cz::BEACON_JITTER_MS / 2));
}

bool poll(uint32_t now) {
    if ((int32_t)(now - s_next) < 0) return false;
    s_next = now + next_delay();

    MsgHeader h{};
    h.magic = MAGIC;
    h.ver   = VERSION;
    h.type  = MSG_BEACON;
    h.src   = s_self.id;
    h.dst   = NODE_BROADCAST;
    h.flags = 0;
    h.seq   = s_seq++;
    h.t_ms  = now;
    const PayloadBeacon b{s_self.id, s_self.zone};
    uint8_t buf[HEADER_SIZE + sizeof(PayloadBeacon)];
    const size_t n = build_frame(buf, sizeof(buf), h, &b, sizeof(b));
    if (!n || !beacon_radio::broadcast(buf, n)) {
        LOGW(MOD, "beacon not sent");
        return false;
    }
    s_sent++;
    return true;
}

uint32_t sent() { return s_sent; }

}  // namespace beacon_sender
