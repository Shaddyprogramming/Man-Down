// =============================================================================
//  stream_sender.h  -  STREAM mode: raw IMU flow to the central's SD card
// -----------------------------------------------------------------------------
//  Data-collection mode (button held at power-on): no inference, every sample
//  goes out in STREAM frames of STREAM_BATCH samples (QoS 0). frag_idx is an
//  8-bit rolling frame counter; the header seq lets the central prove that no
//  frame was lost (stage 2 acceptance: 10 min with a continuous seq).
// =============================================================================
#pragma once

#include <stdint.h>

#include "qos.h"

class StreamSender {
public:
    void begin(uint32_t start_index) { next_ = start_index; }
    // Sends every complete batch available in g_imu_ring.
    void poll(qos::Engine& q, uint8_t dst, uint32_t now);

    uint32_t frames_sent() const { return frames_; }
    uint32_t samples_lost() const { return lost_; }

private:
    uint32_t next_    = 0;
    uint32_t frames_  = 0;
    uint32_t lost_    = 0;
    uint8_t  counter_ = 0;
};
