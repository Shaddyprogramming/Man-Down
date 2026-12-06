// =============================================================================
//  scream_net_q.cpp  -  see scream_net_q.h
// =============================================================================
#include "scream_net_q.h"

#include <math.h>
#include <string.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wsign-compare"
#include "scream_model.h"
#pragma GCC diagnostic pop

#pragma GCC optimize("O2")   // hot loops; the Arduino build uses -Os

namespace screamnet {

using scream::N_FRAMES;
using scream::N_MELS;

static constexpr int32_t QW = 2047;   // 12-bit weights
static constexpr int32_t QX = 2047;   // 12-bit activations
static constexpr int MAX_IN_C = 32;   // largest in_channels (checked at init)
static constexpr int MAX_CH_OUT = 20 * 24;            // largest output channel (layer 1)
static constexpr int A_SIZE = 8 * 22 * 26;            // layer 1 out, padded
static constexpr int B_SIZE = 16 * 12 * 14;           // layer 2 out, padded (>= input, layer 4 out)

// A holds the float features first, then layer outputs (int16).
static union {
    int16_t q[A_SIZE];
    float   f[N_MELS * N_FRAMES];
} s_a;
static_assert(sizeof(s_a.q) >= sizeof(s_a.f), "features must fit in buffer A");
static int16_t s_b[B_SIZE];
static float   s_scale_a[48], s_scale_b[48];   // per-channel scale of A / B contents
static float   s_ch[MAX_CH_OUT];               // one output channel before quantising
static float   s_wf[MAX_IN_C * 9];
static int16_t s_wq[MAX_IN_C * 9];
static bool    s_ready = false;

uint32_t ram_bytes() {
    return sizeof(s_a) + sizeof(s_b) + sizeof(s_scale_a) + sizeof(s_scale_b) + sizeof(s_ch) + sizeof(s_wf) +
           sizeof(s_wq);
}

bool init() {
    s_ready = false;
    int H = N_MELS, W = N_FRAMES;
    int in_c = 1;
    for (int l = 0; l < SCREAM_NUM_LAYERS; ++l) {
        const ScreamLayer& L = SCREAM_LAYERS[l];
        if (L.in_channels != in_c || L.in_channels > MAX_IN_C || L.out_channels > 48) return false;
        if ((int64_t)L.in_channels * 9 * QW * QX >= INT32_MAX) return false;
        const int oh = L.pool ? H / 2 : H, ow = L.pool ? W / 2 : W;
        if (oh * ow > MAX_CH_OUT) return false;
        const bool last = l == SCREAM_NUM_LAYERS - 1;
        const int out_size = L.out_channels * (last ? oh * ow : (oh + 2) * (ow + 2));
        if (out_size > ((l % 2 == 0) ? A_SIZE : B_SIZE)) return false;    // even layers write A, odd B
        H = oh;
        W = ow;
        in_c = L.out_channels;
    }
    if (in_c != SCREAM_FEATURES || SCREAM_NUM_LAYERS % 2 != 0) return false;   // the last output is in B
    if ((N_MELS + 2) * (N_FRAMES + 2) > B_SIZE) return false;                  // padded input in B
    s_ready = true;
    return true;
}

// 3x3 dot product at one output position; 'in' points at the top-left of the
// 3x3 patch in a zero-padded plane of width Wp.
static inline int32_t dot3x3(const int16_t* w, const int16_t* in, int in_c, int plane, int Wp) {
    int32_t acc = 0;
    for (int ic = 0; ic < in_c; ++ic, w += 9, in += plane) {
        const int16_t* r0 = in;
        const int16_t* r1 = in + Wp;
        const int16_t* r2 = in + 2 * Wp;
        acc += w[0] * r0[0] + w[1] * r0[1] + w[2] * r0[2] + w[3] * r1[0] + w[4] * r1[1] + w[5] * r1[2] +
               w[6] * r2[0] + w[7] * r2[1] + w[8] * r2[2];
    }
    return acc;
}

// 3x3 convolution (zero padding 1) + folded BN + ReLU (+ 2x2 max pool).
// in: [in_c][H+2][W+2] int16 with one scale per channel. out: int16, one scale
// per channel, zero-padded for the next layer unless it is the last one.
static void conv(const int16_t* in, const float* in_scale, int H, int W, const ScreamLayer& L, int16_t* out,
                 float* out_scale, bool pad_out) {
    const int Wp = W + 2, plane = (H + 2) * Wp;
    const int step = L.pool ? 2 : 1, oh = H / step, ow = W / step;
    const int pad = pad_out ? 1 : 0, owp = ow + 2 * pad, ohp = oh + 2 * pad;
    const int per = L.in_channels * 9;

    for (int oc = 0; oc < L.out_channels; ++oc) {
        // weights of this output channel, input scales folded in, to 12 bits
        const float* wsrc = SCREAM_WEIGHTS + L.weight_offset + oc * per;
        float m = 0.0f;
        for (int i = 0; i < per; ++i) {
            s_wf[i] = wsrc[i] * in_scale[i / 9];
            m = fmaxf(m, fabsf(s_wf[i]));
        }
        const float ws = m > 0.0f ? m / (float)QW : 1.0f;
        const float winv = 1.0f / ws;
        for (int i = 0; i < per; ++i) s_wq[i] = (int16_t)lroundf(s_wf[i] * winv);
        const float bias = SCREAM_BIASES[L.channel_offset + oc];

        float chmax = 0.0f;
        for (int oy = 0; oy < oh; ++oy) {
            for (int ox = 0; ox < ow; ++ox) {
                // max over the pool positions in the integer domain (ws > 0)
                int32_t best = INT32_MIN;
                for (int dy = 0; dy < step; ++dy)
                    for (int dx = 0; dx < step; ++dx) {
                        const int32_t a = dot3x3(s_wq, in + (oy * step + dy) * Wp + (ox * step + dx),
                                                 L.in_channels, plane, Wp);
                        if (a > best) best = a;
                    }
                float v = (float)best * ws + bias;
                v = v > 0.0f ? v : 0.0f;   // ReLU
                s_ch[oy * ow + ox] = v;
                if (v > chmax) chmax = v;
            }
        }
        const float os = chmax > 0.0f ? chmax / (float)QX : 1.0f;
        const float oinv = 1.0f / os;
        out_scale[oc] = os;
        int16_t* dst = out + oc * ohp * owp;
        if (pad_out) memset(dst, 0, sizeof(int16_t) * ohp * owp);
        for (int oy = 0; oy < oh; ++oy)
            for (int ox = 0; ox < ow; ++ox)
                dst[(oy + pad) * owp + ox + pad] = (int16_t)lroundf(s_ch[oy * ow + ox] * oinv);
    }
}

float predict(const scream::Front& front, const scream::Window& w, float* level) {
    *level = w.rms;
    if (!s_ready) return 0.0f;
    if (w.rms < SCREAM_MIN_RMS) return 0.0f;   // loudness gate, as the float code

    // 1. log-mel features [band][frame] (float, in A). Power scale of the front
    //    end: x32 amplitude (Hann Q14 >> 9) = x1024 power.
    const float gain = (float)(SCREAM_TARGET_RMS / ((double)w.rms + 1e-8) / 32768.0);
    const float g2 = gain * gain / 1024.0f;
    float* x = s_a.f;
    float fmax = 0.0f;
    for (int f = 0; f < N_FRAMES; ++f) {
        const float* mel = front.mel(w.first_frame + f);
        if (!mel) return -1.0f;
        for (int m = 0; m < N_MELS; ++m) {
            const float v = (logf(mel[m] * g2 + SCREAM_LOG_EPS) - SCREAM_FEAT_MEAN) / SCREAM_FEAT_STD;
            x[m * N_FRAMES + f] = v;
            fmax = fmaxf(fmax, fabsf(v));
        }
    }
    if (!front.mel(w.first_frame)) return -1.0f;   // overwritten while we copied

    // 2. features -> 12-bit, zero-padded, into B
    const float fs = fmax > 0.0f ? fmax / (float)QX : 1.0f;
    const float finv = 1.0f / fs;
    const int Wp0 = N_FRAMES + 2;
    memset(s_b, 0, sizeof(int16_t) * (N_MELS + 2) * Wp0);
    for (int m = 0; m < N_MELS; ++m)
        for (int f = 0; f < N_FRAMES; ++f) s_b[(m + 1) * Wp0 + f + 1] = (int16_t)lroundf(x[m * N_FRAMES + f] * finv);
    s_scale_b[0] = fs;

    // 3. convolution layers: B -> A -> B -> A -> B
    int H = N_MELS, W = N_FRAMES;
    for (int l = 0; l < SCREAM_NUM_LAYERS; ++l) {
        const ScreamLayer& L = SCREAM_LAYERS[l];
        const bool last = l == SCREAM_NUM_LAYERS - 1;
        if (l % 2 == 0) conv(s_b, s_scale_b, H, W, L, s_a.q, s_scale_a, !last);
        else            conv(s_a.q, s_scale_a, H, W, L, s_b, s_scale_b, !last);
        if (L.pool) {
            H /= 2;
            W /= 2;
        }
    }

    // 4. average and maximum of every channel, then the last layer (float)
    float logits[2] = {SCREAM_FC_BIAS[0], SCREAM_FC_BIAS[1]};
    const int n = H * W;
    for (int c = 0; c < SCREAM_FEATURES; ++c) {
        const int16_t* ch = s_b + c * n;
        int32_t sum = 0, top = ch[0];
        for (int i = 0; i < n; ++i) {
            sum += ch[i];
            if (ch[i] > top) top = ch[i];
        }
        const float avg = s_scale_b[c] * (float)sum / (float)n;
        const float mx = s_scale_b[c] * (float)top;
        for (int k = 0; k < 2; ++k)
            logits[k] += SCREAM_FC_WEIGHTS[k * 2 * SCREAM_FEATURES + c] * avg +
                         SCREAM_FC_WEIGHTS[k * 2 * SCREAM_FEATURES + SCREAM_FEATURES + c] * mx;
    }
    return 1.0f / (1.0f + expf(logits[0] - logits[1]));   // softmax of 2 classes
}

}  // namespace screamnet
