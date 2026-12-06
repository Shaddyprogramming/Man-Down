// =============================================================================
//  fall_net_q.cpp  -  see fall_net_q.h
// =============================================================================
#include "fall_net_q.h"

#include <math.h>
#include <string.h>

// The exported network (verbatim from the notebook). Its own warnings are not ours.
// Its tables are declared "static const"; read here as constexpr so the compiler
// can build the 12-bit weights itself and keep them in flash (73 KB of RAM saved).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wsign-compare"
#define const constexpr
#include "fall_model.h"
#undef const
#pragma GCC diagnostic pop

// Hot loops: optimise for speed even though the Arduino build uses -Os.
#pragma GCC optimize("O2")

namespace fallnet {

// 12-bit weights and activations: worst case per output = 240 * 2047^2 ~ 1.0e9,
// half of INT32_MAX (largest layer: 48 channels x kernel 5 = 240 products).
static constexpr int32_t QW = 2047;
static constexpr int32_t QX = 2047;

static constexpr int N_WEIGHTS  = (int)(sizeof(FALL_WEIGHTS) / sizeof(FALL_WEIGHTS[0]));
static constexpr int N_CHANNELS = (int)(sizeof(FALL_BIASES) / sizeof(FALL_BIASES[0]));
static constexpr int IN_CHANNELS = 8;                 // ax ay az gx gy gz |a| |g|
static constexpr int MAX_HALF = 4;                    // supports kernels up to 9
static constexpr int XQ_SIZE = FALL_FEATURES * (FALL_WINDOW + 2 * MAX_HALF);

// Integer weights, layout [out][in][kernel], one scale per output channel:
// computed at compile time, exactly as the float code's weights / (max|w| / 2047).
struct QWeights {
    int16_t w[N_WEIGHTS];
    float   scale[N_CHANNELS];
};
constexpr float cabs(float x) { return x < 0.0f ? -x : x; }
constexpr int16_t cround(float x) { return (int16_t)(x < 0.0f ? x - 0.5f : x + 0.5f); }   // = lroundf
constexpr QWeights quantize() {
    QWeights q{};
    for (int l = 0; l < FALL_NUM_LAYERS; ++l) {
        const FallLayer& L = FALL_LAYERS[l];
        const int per = L.in_channels * L.kernel;
        for (int oc = 0; oc < L.out_channels; ++oc) {
            const int base = L.weight_offset + oc * per;
            float m = 0.0f;
            for (int i = 0; i < per; ++i) m = cabs(FALL_WEIGHTS[base + i]) > m ? cabs(FALL_WEIGHTS[base + i]) : m;
            const float scale = m > 0.0f ? m / (float)QW : 1.0f;
            q.scale[L.channel_offset + oc] = scale;
            for (int i = 0; i < per; ++i) q.w[base + i] = cround(FALL_WEIGHTS[base + i] / scale);
        }
    }
    return q;
}
static constexpr QWeights kQ = quantize();
static const int16_t* const s_wq = kQ.w;
static const float* const   s_wscale = kQ.scale;
static int16_t s_xq[XQ_SIZE];                         // padded integer input of the current layer
static float   s_in[IN_CHANNELS * FALL_WINDOW];       // normalised network input [channel][time]
static float   s_buf_a[FALL_BUFFER_A];
static float   s_buf_b[FALL_BUFFER_B];
static bool    s_ready = false;

uint32_t ram_bytes() {   // the integer weights are in flash
    return sizeof(s_xq) + sizeof(s_in) + sizeof(s_buf_a) + sizeof(s_buf_b);
}

bool init() {
    s_ready = false;
    int length = FALL_WINDOW;
    for (int l = 0; l < FALL_NUM_LAYERS; ++l) {
        const FallLayer& L = FALL_LAYERS[l];
        const int per = L.in_channels * L.kernel;
        const int half = L.kernel / 2;
        // Bounds of this implementation (all true for the delivered network).
        if ((int64_t)per * QW * QX >= INT32_MAX) return false;
        if (half > MAX_HALF) return false;
        if (L.in_channels * (length + 2 * half) > XQ_SIZE) return false;
        if (l == 0 && L.in_channels != IN_CHANNELS) return false;
        if (L.weight_offset + L.out_channels * per > N_WEIGHTS) return false;
        if (L.channel_offset + L.out_channels > N_CHANNELS) return false;

        if (L.pool) length /= 2;
    }
    s_ready = true;
    return true;
}

// Dot product of one output position: kernel 5 and 3 unrolled (the delivered network).
static inline int32_t dot(const int16_t* w, const int16_t* x, int in_c, int K, int plen) {
    int32_t acc = 0;
    if (K == 5) {
        for (int ic = 0; ic < in_c; ++ic, w += 5, x += plen)
            acc += w[0] * x[0] + w[1] * x[1] + w[2] * x[2] + w[3] * x[3] + w[4] * x[4];
    } else if (K == 3) {
        for (int ic = 0; ic < in_c; ++ic, w += 3, x += plen)
            acc += w[0] * x[0] + w[1] * x[1] + w[2] * x[2];
    } else {
        for (int ic = 0; ic < in_c; ++ic, w += K, x += plen)
            for (int j = 0; j < K; ++j) acc += w[j] * x[j];
    }
    return acc;
}

float predict(const float* window) {
    if (!s_ready) return 0.0f;

    // 1. the 8 normalised input channels, channel by channel (as the float code)
    for (int t = 0; t < FALL_WINDOW; ++t) {
        const float* s = window + t * 6;
        const float v[IN_CHANNELS] = {s[0], s[1], s[2], s[3], s[4], s[5],
                                      sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]),
                                      sqrtf(s[3] * s[3] + s[4] * s[4] + s[5] * s[5])};
        for (int c = 0; c < IN_CHANNELS; ++c) s_in[c * FALL_WINDOW + t] = (v[c] - FALL_MEAN[c]) / FALL_STD[c];
    }

    // 2. convolution layers: "same" zero padding, folded BN, ReLU, optional max pool 2
    const float* x = s_in;
    int length = FALL_WINDOW;
    for (int l = 0; l < FALL_NUM_LAYERS; ++l) {
        const FallLayer& L = FALL_LAYERS[l];
        float* out = (l % 2 == 0) ? s_buf_a : s_buf_b;
        const int K = L.kernel, half = K / 2, plen = length + 2 * half;
        const int n = L.in_channels * length;

        float m = 0.0f;
        for (int i = 0; i < n; ++i) m = fmaxf(m, fabsf(x[i]));
        const float xscale = m > 0.0f ? m / (float)QX : 1.0f;
        const float inv = 1.0f / xscale;
        for (int ic = 0; ic < L.in_channels; ++ic) {
            int16_t* d = s_xq + ic * plen;
            for (int j = 0; j < half; ++j) d[j] = d[plen - 1 - j] = 0;
            const float* src = x + ic * length;
            for (int t = 0; t < length; ++t) d[half + t] = (int16_t)lroundf(src[t] * inv);
        }

        const int out_len = L.pool ? length / 2 : length;
        const int step = L.pool ? 2 : 1;
        for (int oc = 0; oc < L.out_channels; ++oc) {
            const int16_t* w = s_wq + L.weight_offset + oc * L.in_channels * K;
            const float scale = xscale * s_wscale[L.channel_offset + oc];
            const float bias = FALL_BIASES[L.channel_offset + oc];
            for (int ot = 0; ot < out_len; ++ot) {
                // max over the pool positions in the integer domain (scale > 0)
                int32_t best = dot(w, s_xq + ot * step, L.in_channels, K, plen);
                if (step == 2) {
                    const int32_t b2 = dot(w, s_xq + ot * step + 1, L.in_channels, K, plen);
                    if (b2 > best) best = b2;
                }
                const float v = (float)best * scale + bias;
                out[oc * out_len + ot] = v > 0.0f ? v : 0.0f;   // ReLU
            }
        }
        if (L.pool) length /= 2;
        x = out;
    }

    // 3. average and maximum of every channel over time, then the last layer (float)
    float logits[2] = {FALL_FC_BIAS[0], FALL_FC_BIAS[1]};
    for (int c = 0; c < FALL_FEATURES; ++c) {
        const float* ch = x + c * length;
        float sum = 0.0f, top = ch[0];
        for (int t = 0; t < length; ++t) {
            sum += ch[t];
            if (ch[t] > top) top = ch[t];
        }
        const float avg = sum / (float)length;
        for (int k = 0; k < 2; ++k)
            logits[k] += FALL_FC_WEIGHTS[k * 2 * FALL_FEATURES + c] * avg +
                         FALL_FC_WEIGHTS[k * 2 * FALL_FEATURES + FALL_FEATURES + c] * top;
    }
    return 1.0f / (1.0f + expf(logits[0] - logits[1]));   // softmax of 2 classes
}

}  // namespace fallnet
