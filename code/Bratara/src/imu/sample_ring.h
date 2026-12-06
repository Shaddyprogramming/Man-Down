// =============================================================================
//  sample_ring.h  -  4 s circular buffer of IMU samples (single writer)
// -----------------------------------------------------------------------------
//  Writer: imu_task. Readers: infer_task (last 50), comm_task (STREAM).
//  Every sample gets an absolute index (0, 1, 2, ...); readers ask by index
//  so they can detect overruns. Copies run inside a short critical section.
// =============================================================================
#pragma once

#include <freertos/FreeRTOS.h>
#include <stdint.h>

#include "config.h"
#include "imu_sample.h"

class SampleRing {
public:
    static constexpr uint16_t CAPACITY = cfg::tag::RING_SAMPLES;

    void push(const ImuSample& s);

    // Total samples ever pushed (index of the next sample).
    uint32_t total() const;

    // Copy the newest n samples, oldest first. False if fewer are available.
    bool copy_last(ImuSample* out, uint16_t n) const;

    // Copy up to 'max' samples starting at absolute index 'from'.
    // If 'from' was already overwritten, copying starts at the oldest kept
    // sample and *skipped tells how many were lost. Returns samples copied.
    uint16_t copy_from(uint32_t from, ImuSample* out, uint16_t max, uint32_t* skipped) const;

private:
    ImuSample            buf_[CAPACITY] = {};
    volatile uint32_t    total_ = 0;
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

// The one ring of the bracelet (defined in sample_ring.cpp).
extern SampleRing g_imu_ring;
