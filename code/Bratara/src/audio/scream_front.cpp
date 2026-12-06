// =============================================================================
//  scream_front.cpp  -  see scream_front.h
// =============================================================================
#include "scream_front.h"

#include <math.h>
#include <string.h>

// The exported network (verbatim from the notebook). Its own warnings are not ours.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wsign-compare"
#include "scream_model.h"
#pragma GCC diagnostic pop

#pragma GCC optimize("O2")   // hot loops; the Arduino build uses -Os

namespace scream {

static_assert(N_FFT == SCREAM_N_FFT && HOP == SCREAM_HOP && N_MELS == SCREAM_N_MELS &&
              N_FRAMES == SCREAM_N_FRAMES && WINDOW == SCREAM_WINDOW && STEP == SCREAM_STEP,
              "the exported scream network changed its front end: update scream_front.h");
static_assert(WINDOW % HOP == 0 && STEP % HOP == 0, "windows must start on a frame");
static_assert((N_FRAMES - 1) * HOP + N_FFT <= WINDOW, "last frame inside the window");
static_assert(MEL_RING > N_FRAMES + 8, "ring must outlive the copy of a window");
static_assert(AUDIO_RING >= N_FFT && (AUDIO_RING & (AUDIO_RING - 1)) == 0, "audio ring");

static constexpr int Q_TW = 30;      // twiddles in Q30
static constexpr int HANN_Q = 14;    // Hann window in Q14
static constexpr int IN_SHIFT = 9;   // (x - mean) * hann_q14 >> 9: 5 extra bits, |in| <= 2^21
static int32_t s_cos[N_FFT / 2], s_sin[N_FFT / 2];
static int16_t s_hann[N_FFT];
static int32_t s_re[N_FFT], s_im[N_FFT];   // one FFT at a time (only the ADC task pushes)
static float   s_pow[N_FFT / 2 + 1];

bool front_init() {
    if (SCREAM_MEL_FIRST[0] < 2) return false;   // DC equivalence needs the mel bands above FFT bin 1
    for (int k = 0; k < N_FFT / 2; ++k) {
        s_cos[k] = (int32_t)lround(cos(2.0 * M_PI * k / N_FFT) * (1 << Q_TW));
        s_sin[k] = (int32_t)lround(sin(2.0 * M_PI * k / N_FFT) * (1 << Q_TW));
    }
    for (int i = 0; i < N_FFT; ++i) s_hann[i] = (int16_t)lroundf(SCREAM_HANN[i] * (1 << HANN_Q));
    return true;
}

// Same radix-2 decimation-in-time FFT as the float code, in integers.
// |input| <= 2^21, grows <= 2^9 -> |output| <= 2^30; products in int64.
static void fft() {
    for (int i = 1, j = 0; i < N_FFT; ++i) {
        int bit = N_FFT >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            int32_t t = s_re[i]; s_re[i] = s_re[j]; s_re[j] = t;
            t = s_im[i]; s_im[i] = s_im[j]; s_im[j] = t;
        }
    }
    for (int len = 2; len <= N_FFT; len <<= 1) {
        const int half = len >> 1, step = N_FFT / len;
        for (int i = 0; i < N_FFT; i += len) {
            for (int k = 0; k < half; ++k) {
                const int64_t wr = s_cos[k * step], wi = -(int64_t)s_sin[k * step];
                const int a = i + k, b = a + half;
                const int32_t vr = (int32_t)((s_re[b] * wr - s_im[b] * wi) >> Q_TW);
                const int32_t vi = (int32_t)((s_re[b] * wi + s_im[b] * wr) >> Q_TW);
                s_re[b] = s_re[a] - vr; s_im[b] = s_im[a] - vi;
                s_re[a] += vr;          s_im[a] += vi;
            }
        }
    }
}

void Front::reset() {
    memset(audio_, 0, sizeof(audio_));
    memset(mel_, 0, sizeof(mel_));
    memset(hop_sum_, 0, sizeof(hop_sum_));
    memset(hop_sq_, 0, sizeof(hop_sq_));
    total_ = 0;
    frames_ = 0;
    cur_sum_ = 0;
    cur_sq_ = 0;
}

void Front::compute_frame() {
    // frame k = samples [HOP*k, HOP*k + N_FFT), the newest N_FFT samples
    const uint32_t start = total_ - N_FFT;
    int32_t sum = 0;
    for (int i = 0; i < N_FFT; ++i) sum += audio_[(start + i) & (AUDIO_RING - 1)];
    const int32_t mean = sum / N_FFT;   // any constant offset is invisible above bin 1
    for (int i = 0; i < N_FFT; ++i) {
        s_re[i] = ((audio_[(start + i) & (AUDIO_RING - 1)] - mean) * (int32_t)s_hann[i]) >> IN_SHIFT;
        s_im[i] = 0;
    }
    fft();
    for (int b = 0; b <= N_FFT / 2; ++b)
        s_pow[b] = (float)((int64_t)s_re[b] * s_re[b] + (int64_t)s_im[b] * s_im[b]);

    float* out = mel_[frames_ % MEL_RING];
    for (int m = 0; m < N_MELS; ++m) {
        const float* w = SCREAM_MEL_WEIGHTS + SCREAM_MEL_OFFSET[m];
        const float* p = s_pow + SCREAM_MEL_FIRST[m];
        float acc = 0.0f;
        for (int j = 0; j < SCREAM_MEL_COUNT[m]; ++j) acc += w[j] * p[j];
        out[m] = acc;
    }
    frames_ = frames_ + 1;
}

bool Front::push(int16_t sample, Window* out) {
    audio_[total_ & (AUDIO_RING - 1)] = sample;
    total_++;
    cur_sum_ += sample;
    cur_sq_ += (int32_t)sample * sample;

    if (total_ >= (uint32_t)N_FFT && (total_ - N_FFT) % HOP == 0) compute_frame();

    if (total_ % HOP != 0) return false;
    const uint32_t hop = total_ / HOP - 1;   // index of the hop just finished
    hop_sum_[hop % HOPS_PER_WINDOW] = cur_sum_;
    hop_sq_[hop % HOPS_PER_WINDOW] = cur_sq_;
    cur_sum_ = 0;
    cur_sq_ = 0;

    if (total_ < (uint32_t)WINDOW || (total_ - WINDOW) % STEP != 0) return false;
    // The ring holds exactly the window's 50 hops: same double math as the float code.
    double s = 0.0, q = 0.0;
    for (int h = 0; h < HOPS_PER_WINDOW; ++h) {
        s += hop_sum_[h];
        q += (double)hop_sq_[h];
    }
    const double mean = s / WINDOW;
    double var = q / WINDOW - mean * mean;
    if (var < 0.0) var = 0.0;
    out->index = (total_ - WINDOW) / STEP;
    out->first_frame = out->index * FRAMES_PER_STEP;
    out->rms = (float)(sqrt(var) / 32768.0);
    out->own_noise = false;
    return true;
}

const float* Front::mel(uint32_t frame) const {
    const uint32_t done = frames_;
    if (frame >= done || done - frame > (uint32_t)MEL_RING) return nullptr;
    return mel_[frame % MEL_RING];
}

bool Decision::update(const Window& w, float p) {
    if (have_last_ && w.index != last_index_ + 1) run_ = 0;   // a window was skipped
    have_last_ = true;
    last_index_ = w.index;
    run_ = p >= SCREAM_THRESHOLD ? run_ + 1 : 0;
    const uint32_t end = (uint32_t)WINDOW + w.index * (uint32_t)STEP;
    if (run_ >= SCREAM_CONSECUTIVE && (!alarmed_ || end - last_alarm_end_ > (uint32_t)SCREAM_REFRACTORY)) {
        alarmed_ = true;
        last_alarm_end_ = end;
        return true;
    }
    return false;
}

}  // namespace scream
