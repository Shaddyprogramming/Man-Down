// scream_detector.h - scream detection for an ESP32 with a microphone. Plain C++, no libraries needed.
// Written by train_scream_detector.ipynb together with scream_model.h (the trained network).
//
// Feed it 16-bit audio at SCREAM_SAMPLE_RATE_HZ (16 kHz, mono). Two ways to use it:
//
//   ScreamDetector detector;                       // one global object (about 75 KB of RAM)
//
//   1. one task / one thread:                      if (detector.addSample(s)) { /* scream! */ }
//   2. microphone task + main loop (recommended, the network takes ~100-200 ms):
//        microphone task:   detector.push(samples, n);
//        main loop:         if (detector.process()) { /* scream! */ }
//
//   detector.probability();                        // scream probability of the latest window (0..1)
//   detector.level();                              // loudness of the latest window (full scale = 1.0), to tune SCREAM_MIN_RMS
//
// Every SCREAM_STEP samples the last SCREAM_WINDOW samples are analysed: DC offset removed, scaled to a fixed loudness,
// log-mel spectrogram, network. Windows quieter than SCREAM_MIN_RMS are not analysed (probability 0). An alarm needs
// SCREAM_CONSECUTIVE windows in a row above SCREAM_THRESHOLD, then SCREAM_REFRACTORY samples of quiet.
#ifndef SCREAM_DETECTOR_H
#define SCREAM_DETECTOR_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "scream_model.h"

class ScreamDetector {
 public:
  ScreamDetector() {
    for (int k = 0; k < SCREAM_N_FFT / 2; k++) {
      cos_[k] = (float)cos(2.0 * 3.14159265358979323846 * k / SCREAM_N_FFT);
      sin_[k] = (float)sin(2.0 * 3.14159265358979323846 * k / SCREAM_N_FFT);
    }
    reset();
  }

  void reset() {
    memset(ring_, 0, sizeof(ring_));
    total_ = 0;
    next_end_ = SCREAM_WINDOW;
    run_ = 0;
    last_alarm_ = -1000000000L;
    probability_ = 0.0f;
    level_ = 0.0f;
  }

  // Stores samples (safe to call from another task than process(): one writer, one reader).
  void push(const int16_t* samples, int n) {
    for (int i = 0; i < n; i++) {
      ring_[total_ % SCREAM_RING] = samples[i];
      total_ = total_ + 1;
    }
  }

  // Runs the network if a window is due. Returns true exactly once per detected scream.
  bool process() {
    const long total = total_;
    if (total < next_end_) return false;
    const long spare = SCREAM_RING - SCREAM_WINDOW;           // how far behind the newest sample a window may end
    if (total - next_end_ > spare) {                          // too slow: the oldest samples are gone, skip ahead
      next_end_ += ((total - next_end_ - spare) / SCREAM_STEP + 1) * SCREAM_STEP;
      run_ = 0;
      if (total < next_end_) return false;
    }
    const long end = next_end_;
    next_end_ += SCREAM_STEP;
    probability_ = predictRing(ring_, (int)((end - SCREAM_WINDOW) % SCREAM_RING), SCREAM_RING);
    run_ = probability_ >= SCREAM_THRESHOLD ? run_ + 1 : 0;
    if (run_ >= SCREAM_CONSECUTIVE && end - last_alarm_ > SCREAM_REFRACTORY) {
      last_alarm_ = end;
      return true;
    }
    return false;
  }

  // push() one sample and process(); for single-task use. Returns true exactly once per detected scream.
  bool addSample(int16_t sample) {
    push(&sample, 1);
    return process();
  }

  float probability() const { return probability_; }
  float level() const { return level_; }
  long samples() const { return total_; }

  // Scream probability of one window: SCREAM_WINDOW samples, oldest first.
  float predict(const int16_t* window) { return predictRing(window, 0, SCREAM_WINDOW); }

  // The same for a window that starts at index `start` of a ring buffer of `size` samples.
  float predictRing(const int16_t* buf, int start, int size) {
    // 1. DC offset and loudness
    double sum = 0.0, sum2 = 0.0;
    int idx = start;
    for (int t = 0; t < SCREAM_WINDOW; t++) {
      const double v = buf[idx];
      sum += v;
      sum2 += v * v;
      if (++idx >= size) idx = 0;
    }
    const double mean = sum / SCREAM_WINDOW;
    double var = sum2 / SCREAM_WINDOW - mean * mean;
    if (var < 0.0) var = 0.0;
    const double rms = sqrt(var) / 32768.0;
    level_ = (float)rms;
    if (rms < SCREAM_MIN_RMS) return 0.0f;                    // loudness gate
    const float mean_f = (float)mean;
    const float gain = (float)(SCREAM_TARGET_RMS / (rms + 1e-8) / 32768.0);

    // 2. log-mel spectrogram, written as [band][frame] into buf_b_ (normalised)
    float* x = buf_b_;
    for (int f = 0; f < SCREAM_N_FRAMES; f++) {
      idx = start + f * SCREAM_HOP;
      if (idx >= size) idx -= size;
      for (int i = 0; i < SCREAM_N_FFT; i++) {
        re_[i] = ((float)buf[idx] - mean_f) * gain * SCREAM_HANN[i];
        im_[i] = 0.0f;
        if (++idx >= size) idx = 0;
      }
      fft();
      for (int b = 0; b <= SCREAM_N_FFT / 2; b++) power_[b] = re_[b] * re_[b] + im_[b] * im_[b];
      for (int m = 0; m < SCREAM_N_MELS; m++) {
        const float* w = SCREAM_MEL_WEIGHTS + SCREAM_MEL_OFFSET[m];
        const float* p = power_ + SCREAM_MEL_FIRST[m];
        float acc = 0.0f;
        for (int j = 0; j < SCREAM_MEL_COUNT[m]; j++) acc += w[j] * p[j];
        x[m * SCREAM_N_FRAMES + f] = (logf(acc + SCREAM_LOG_EPS) - SCREAM_FEAT_MEAN) / SCREAM_FEAT_STD;
      }
    }

    // 3. network
    int h = SCREAM_N_MELS, w = SCREAM_N_FRAMES;
    for (int l = 0; l < SCREAM_NUM_LAYERS; l++) {
      const ScreamLayer& L = SCREAM_LAYERS[l];
      float* out = (l % 2 == 0) ? buf_a_ : buf_b_;
      conv3x3(x, L.in_channels, h, w, out, L.out_channels, SCREAM_WEIGHTS + L.weight_offset, SCREAM_BIASES + L.channel_offset, L.pool);
      if (L.pool) { h /= 2; w /= 2; }
      x = out;
    }
    // average and maximum of every channel, then the last layer
    float logits[2] = {SCREAM_FC_BIAS[0], SCREAM_FC_BIAS[1]};
    for (int c = 0; c < SCREAM_FEATURES; c++) {
      const float* ch = x + c * h * w;
      float s = 0.0f, top = ch[0];
      for (int i = 0; i < h * w; i++) {
        s += ch[i];
        if (ch[i] > top) top = ch[i];
      }
      const float avg = s / (float)(h * w);
      for (int k = 0; k < 2; k++)
        logits[k] += SCREAM_FC_WEIGHTS[k * 2 * SCREAM_FEATURES + c] * avg + SCREAM_FC_WEIGHTS[k * 2 * SCREAM_FEATURES + SCREAM_FEATURES + c] * top;
    }
    return 1.0f / (1.0f + expf(logits[0] - logits[1]));       // softmax of 2 classes
  }

 private:
  // in-place 512-point FFT of re_ / im_ (radix 2, decimation in time)
  void fft() {
    const int N = SCREAM_N_FFT;
    for (int i = 1, j = 0; i < N; i++) {
      int bit = N >> 1;
      for (; j & bit; bit >>= 1) j ^= bit;
      j ^= bit;
      if (i < j) {
        float t = re_[i]; re_[i] = re_[j]; re_[j] = t;
        t = im_[i]; im_[i] = im_[j]; im_[j] = t;
      }
    }
    for (int len = 2; len <= N; len <<= 1) {
      const int half = len >> 1, step = N / len;
      for (int i = 0; i < N; i += len) {
        for (int k = 0; k < half; k++) {
          const float wr = cos_[k * step], wi = -sin_[k * step];
          const int a = i + k, b = i + k + half;
          const float vr = re_[b] * wr - im_[b] * wi, vi = re_[b] * wi + im_[b] * wr;
          re_[b] = re_[a] - vr; im_[b] = im_[a] - vi;
          re_[a] += vr;         im_[a] += vi;
        }
      }
    }
  }

  // 3x3 convolution (zero padding 1) + folded batch norm + ReLU, then a 2x2 max pool when pool != 0. Layout [channel][row][column].
  static void conv3x3(const float* in, int in_c, int H, int W, float* out, int out_c,
                      const float* weights, const float* biases, int pool) {
    const int oh = pool ? H / 2 : H, ow = pool ? W / 2 : W;
    const int step = pool ? 2 : 1;
    for (int oc = 0; oc < out_c; oc++) {
      const float* wk = weights + oc * in_c * 9;
      for (int oy = 0; oy < oh; oy++) {
        for (int ox = 0; ox < ow; ox++) {
          float best = 0.0f;                                  // ReLU
          for (int dy = 0; dy < step; dy++) {
            for (int dx = 0; dx < step; dx++) {
              const int y = oy * step + dy, xx = ox * step + dx;
              float acc = biases[oc];
              for (int ic = 0; ic < in_c; ic++) {
                const float* src = in + ic * H * W;
                const float* k = wk + ic * 9;
                for (int ky = 0; ky < 3; ky++) {
                  const int yy = y + ky - 1;
                  if (yy < 0 || yy >= H) continue;
                  for (int kx = 0; kx < 3; kx++) {
                    const int x2 = xx + kx - 1;
                    if (x2 < 0 || x2 >= W) continue;
                    acc += k[ky * 3 + kx] * src[yy * W + x2];
                  }
                }
              }
              if (acc > best) best = acc;
            }
          }
          out[(oc * oh + oy) * ow + ox] = best;
        }
      }
    }
  }

  int16_t ring_[SCREAM_RING];
  float cos_[SCREAM_N_FFT / 2], sin_[SCREAM_N_FFT / 2];
  float re_[SCREAM_N_FFT], im_[SCREAM_N_FFT], power_[SCREAM_N_FFT / 2 + 1];
  float buf_a_[SCREAM_BUFFER_A];
  float buf_b_[SCREAM_BUFFER_B];
  volatile long total_;
  long next_end_;
  long last_alarm_;
  int run_;
  float probability_;
  float level_;
};

#endif  // SCREAM_DETECTOR_H
