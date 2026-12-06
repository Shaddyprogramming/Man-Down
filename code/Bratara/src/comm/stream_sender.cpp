// =============================================================================
//  stream_sender.cpp
// =============================================================================
#include "stream_sender.h"

#include "config.h"
#include "imu/sample_ring.h"
#include "log.h"

static const char* MOD = "STREAM";

void StreamSender::poll(qos::Engine& q, uint8_t dst, uint32_t now) {
    static_assert(cfg::tag::STREAM_BATCH <= proto::IMU_MAX_PER_FRAME, "STREAM_BATCH too big");
    ImuSample batch[cfg::tag::STREAM_BATCH];

    while (g_imu_ring.total() - next_ >= cfg::tag::STREAM_BATCH) {
        uint32_t skipped = 0;
        const uint16_t n = g_imu_ring.copy_from(next_, batch, cfg::tag::STREAM_BATCH, &skipped);
        if (skipped) {
            lost_ += skipped;
            LOGW(MOD, "ring overrun, %lu samples lost", (unsigned long)skipped);
        }
        next_ += skipped + n;
        if (n == 0) break;

        proto::PayloadImuFrag p;
        p.event_id = 0;
        p.frag_idx = counter_++;
        p.frag_cnt = 0;
        p.n = (uint8_t)n;
        for (uint16_t i = 0; i < n; ++i)
            for (uint8_t a = 0; a < proto::IMU_AXES; ++a) p.s[i][a] = batch[i].raw[a];
        if (q.send(dst, proto::MSG_STREAM, &p, proto::imu_payload_len(p.n), qos::qos0(), now))
            frames_++;
    }
}
