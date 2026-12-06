// =============================================================================
//  scream_front.h  -  Streaming log-mel front end of the scream network (pure logic)
// -----------------------------------------------------------------------------
//  The notebook's ScreamDetector keeps 1.5 s of audio (48 KB) and, every 0.5 s,
//  computes 49 float FFTs in one go: ~100 M instructions on a C3 without FPU,
//  and RAM the bracelet does not have. Here the same spectrogram is built while
//  the audio arrives:
//    * one 512-point FFT every 320 samples (20 ms), in integers (int64 products,
//      Q30 twiddles): ~1 ms of CPU, no big audio buffer (1024 samples)
//    * its 40 mel energies go into a ring of MEL_RING frames (float)
//    * every 8000 samples a window (16000 samples = 49 frames) is complete:
//      its mean and RMS come from per-hop sums, exactly as the float code
//  Same numbers as the float code, because:
//    * the window's DC removal only touches FFT bins 0-1 (periodic Hann) and the
//      first mel band starts at bin 4, so removing each frame's own mean instead
//      changes nothing the network sees
//    * the loudness gain g only scales the power by g^2, applied before the log
//  scream_net_q.cpp turns a window into the probability. Checked against the
//  notebook's float code and test data by tools/host_tests (make scream).
// =============================================================================
#pragma once

#include <stdint.h>

namespace scream {

constexpr int N_FFT    = 512;
constexpr int HOP      = 320;
constexpr int N_MELS   = 40;
constexpr int N_FRAMES = 49;
constexpr int WINDOW   = 16000;   // samples per window (1 s)
constexpr int STEP     = 8000;    // a window every 0.5 s
constexpr int HOPS_PER_WINDOW = WINDOW / HOP;   // 50
constexpr int FRAMES_PER_STEP = STEP / HOP;     // 25
constexpr int MEL_RING = 64;      // frames kept: a window (49) + ~300 ms for the network task to copy it
constexpr int AUDIO_RING = 1024;  // >= N_FFT, power of 2

struct Window {
    uint32_t index;        // 0, 1, 2, ... (gaps = windows skipped)
    uint32_t first_frame;  // global frame index of its first frame
    float    rms;          // DC removed, full scale = 1.0 (the float code's level())
    bool     own_noise;    // the bracelet's buzzer sounded during it (set by adc_stream)
};

class Front {
public:
    void reset();
    // One 16 kHz sample. True when a window is complete (then *out is filled).
    bool push(int16_t sample, Window* out);
    // 40 mel energies of a global frame (before the loudness gain); nullptr if
    // not computed yet or already overwritten in the ring.
    const float* mel(uint32_t frame) const;
    uint32_t frames_done() const { return frames_; }

private:
    void compute_frame();

    int16_t  audio_[AUDIO_RING];
    uint32_t total_ = 0;            // samples pushed
    volatile uint32_t frames_ = 0;  // frames computed (another task reads mel())
    float    mel_[MEL_RING][N_MELS];
    // per-hop sums for the window mean / RMS (exact integers)
    int32_t  hop_sum_[HOPS_PER_WINDOW];
    int64_t  hop_sq_[HOPS_PER_WINDOW];
    int32_t  cur_sum_ = 0;
    int64_t  cur_sq_ = 0;
};

// The float code's alarm rule: SCREAM_CONSECUTIVE windows in a row with
// p >= SCREAM_THRESHOLD (a skipped window breaks the run), then no new alarm for
// SCREAM_REFRACTORY samples.
class Decision {
public:
    bool update(const Window& w, float p);   // true exactly once per scream
    void reset() { run_ = 0; have_last_ = false; }

private:
    int      run_ = 0;
    bool     have_last_ = false;
    uint32_t last_index_ = 0;
    bool     alarmed_ = false;
    uint32_t last_alarm_end_ = 0;   // sample index where the alarm window ended
};

// Twiddles and the integer Hann window (call once before using any Front).
// False if the exported network breaks an assumption of this front end.
bool front_init();

}  // namespace scream
