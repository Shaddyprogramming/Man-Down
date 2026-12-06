// fall_detector.h - fall detection for an ESP32 on the LEFT wrist. Plain C++, no libraries needed.
// Written by train_fall_detector.ipynb together with fall_model.h (the trained network).
//
// Feed it one sample every 1/FALL_SAMPLE_RATE_HZ seconds (25 Hz = every 40 ms):
//   acceleration in g (gravity included, as every accelerometer measures it) and rotation in degrees per second.
//   The network was trained with the device turned every possible way, so the sensor may sit on the wrist in any
//   orientation, as long as it is strapped firmly to the LEFT wrist and x, y, z of both sensors are the same axes.
//
//   FallDetector detector;                        // one global object (about 25 KB of RAM)
//   if (detector.addSample(ax, ay, az, gx, gy, gz)) { /* fall! */ }
//   detector.probability();                       // fall probability of the latest window (0..1)
#ifndef FALL_DETECTOR_H
#define FALL_DETECTOR_H

#include <math.h>
#include <stdint.h>
#include "fall_model.h"

class FallDetector {
 public:
  FallDetector() { reset(); }

  void reset() {
    count_ = 0;
    head_ = 0;
    run_ = 0;
    last_alarm_ = -1000000000L;
    probability_ = 0.0f;
  }

  // Adds one sample. Returns true exactly once per detected fall.
  bool addSample(float ax, float ay, float az, float gx, float gy, float gz) {
    float* row = ring_[head_];
    row[0] = ax; row[1] = ay; row[2] = az; row[3] = gx; row[4] = gy; row[5] = gz;
    head_ = (head_ + 1) % FALL_WINDOW;
    count_++;
    if (count_ < FALL_WINDOW || (count_ - FALL_WINDOW) % FALL_STEP != 0) return false;

    for (int i = 0; i < FALL_WINDOW; i++) {                 // oldest sample first
      const float* src = ring_[(head_ + i) % FALL_WINDOW];
      for (int c = 0; c < 6; c++) window_[i][c] = src[c];
    }
    probability_ = predict(&window_[0][0]);
    run_ = probability_ >= FALL_THRESHOLD ? run_ + 1 : 0;
    if (run_ >= FALL_CONSECUTIVE && count_ - last_alarm_ > FALL_REFRACTORY) {
      last_alarm_ = count_;
      return true;
    }
    return false;
  }

  float probability() const { return probability_; }
  long samples() const { return count_; }

  // Fall probability of one window: FALL_WINDOW rows of (ax, ay, az, gx, gy, gz), oldest first.
  float predict(const float* window) {
    float* x = buf_b_;                                       // 8 normalised input channels, channel by channel
    for (int t = 0; t < FALL_WINDOW; t++) {
      const float* s = window + t * 6;
      float v[8] = {s[0], s[1], s[2], s[3], s[4], s[5],
                    sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]),
                    sqrtf(s[3] * s[3] + s[4] * s[4] + s[5] * s[5])};
      for (int c = 0; c < 8; c++) x[c * FALL_WINDOW + t] = (v[c] - FALL_MEAN[c]) / FALL_STD[c];
    }
    int length = FALL_WINDOW;
    for (int l = 0; l < FALL_NUM_LAYERS; l++) {
      const FallLayer& L = FALL_LAYERS[l];
      float* out = (l % 2 == 0) ? buf_a_ : buf_b_;
      conv1d(x, L.in_channels, length, out, L.out_channels, L.kernel,
             FALL_WEIGHTS + L.weight_offset, FALL_BIASES + L.channel_offset, L.pool);
      if (L.pool) length /= 2;
      x = out;
    }
    // average and maximum of every channel over time, then the last layer
    float logits[2] = {FALL_FC_BIAS[0], FALL_FC_BIAS[1]};
    for (int c = 0; c < FALL_FEATURES; c++) {
      const float* ch = x + c * length;
      float sum = 0.0f, top = ch[0];
      for (int t = 0; t < length; t++) {
        sum += ch[t];
        if (ch[t] > top) top = ch[t];
      }
      const float avg = sum / (float)length;
      for (int k = 0; k < 2; k++)
        logits[k] += FALL_FC_WEIGHTS[k * 2 * FALL_FEATURES + c] * avg + FALL_FC_WEIGHTS[k * 2 * FALL_FEATURES + FALL_FEATURES + c] * top;
    }
    return 1.0f / (1.0f + expf(logits[0] - logits[1]));    // softmax of 2 classes
  }

 private:
  // 1D convolution ("same" zero padding) + folded batch norm + ReLU, then a 2-step max pool when pool != 0
  static void conv1d(const float* in, int in_c, int length, float* out, int out_c, int kernel,
                     const float* weights, const float* biases, int pool) {
    const int half = kernel / 2;
    const int out_len = pool ? length / 2 : length;
    const int step = pool ? 2 : 1;
    for (int oc = 0; oc < out_c; oc++) {
      const float* w = weights + oc * in_c * kernel;
      for (int ot = 0; ot < out_len; ot++) {
        float best = 0.0f;                                   // ReLU
        for (int d = 0; d < step; d++) {
          const int t = ot * step + d;
          float acc = biases[oc];
          for (int ic = 0; ic < in_c; ic++) {
            const float* src = in + ic * length;
            const float* k = w + ic * kernel;
            for (int j = 0; j < kernel; j++) {
              const int tt = t + j - half;
              if (tt >= 0 && tt < length) acc += k[j] * src[tt];
            }
          }
          if (acc > best) best = acc;
        }
        out[oc * out_len + ot] = best;
      }
    }
  }

  float ring_[FALL_WINDOW][6];
  float window_[FALL_WINDOW][6];
  float buf_a_[FALL_BUFFER_A];
  float buf_b_[FALL_BUFFER_B];
  long count_;
  int head_;
  int run_;
  long last_alarm_;
  float probability_;
};

#endif  // FALL_DETECTOR_H
