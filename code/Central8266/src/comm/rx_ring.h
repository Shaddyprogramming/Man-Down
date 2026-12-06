// =============================================================================
//  rx_ring.h  -  Single-producer / single-consumer ring of received frames
// -----------------------------------------------------------------------------
//  ESP8266 has no FreeRTOS queues: the ESP-NOW receive callback (SDK context)
//  pushes, loop() pops. Lock-free: only the producer writes head_, only the
//  consumer writes tail_. One slot stays empty to tell full from empty.
// =============================================================================
#pragma once

#include <stdint.h>
#include <string.h>

#include "protocol.h"

struct RxFrame {
    uint8_t mac[6];
    uint8_t len;
    uint8_t data[proto::MAX_FRAME];
};

template <uint8_t N>
class RxRing {
public:
    // Producer (callback). Returns false when full (frame dropped).
    bool push(const uint8_t* mac, const uint8_t* data, uint8_t len) {
        const uint8_t h = head_;
        const uint8_t next = (uint8_t)((h + 1) % N);
        if (next == tail_) {
            dropped_ = dropped_ + 1;
            return false;
        }
        memcpy(buf_[h].mac, mac, 6);
        buf_[h].len = len;
        memcpy(buf_[h].data, data, len);
        __sync_synchronize();
        head_ = next;
        return true;
    }

    // Consumer (loop). Returns false when empty.
    bool pop(RxFrame& out) {
        const uint8_t t = tail_;
        if (t == head_) return false;
        __sync_synchronize();
        out = buf_[t];
        tail_ = (uint8_t)((t + 1) % N);
        return true;
    }

    uint32_t dropped() const { return dropped_; }

private:
    RxFrame           buf_[N];
    volatile uint8_t  head_ = 0;
    volatile uint8_t  tail_ = 0;
    volatile uint32_t dropped_ = 0;
};
