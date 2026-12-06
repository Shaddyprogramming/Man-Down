// =============================================================================
//  adc_stream.cpp  -  see adc_stream.h
// =============================================================================
#include "adc_stream.h"

#include <Arduino.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_continuous.h>

#include "app/tag_app.h"
#include "config.h"
#include "log.h"
#include "sense/pulse.h"

namespace adc_stream {

namespace ct = cfg::tag;
static const char* MOD = "ADC";

static constexpr uint32_t FRAME_BYTES = 256 * SOC_ADC_DIGI_RESULT_BYTES;   // 4 ms of conversions
static constexpr uint32_t POOL_BYTES  = 4 * FRAME_BYTES;                   // 16 ms of slack

static adc_continuous_handle_t s_adc = nullptr;
static adc_cali_handle_t       s_cali = nullptr;
static adc_channel_t           s_ch_mic, s_ch_pulse;
static QueueHandle_t           s_windows = nullptr;
static scream::Front           s_front;
static PulseProcessor          s_pulse;
static volatile uint32_t       s_overflows = 0;
static uint8_t                 s_buf[FRAME_BYTES];

const scream::Front& front() { return s_front; }

static bool IRAM_ATTR on_pool_ovf(adc_continuous_handle_t, const adc_continuous_evt_data_t*, void*) {
    s_overflows = s_overflows + 1;   // audio gap: the next window's run of hits restarts
    return false;
}

static adc_atten_t atten_of(uint8_t db) {
    return db >= 12 ? ADC_ATTEN_DB_12 : db >= 6 ? ADC_ATTEN_DB_6 : ADC_ATTEN_DB_0;
}

static bool make_cali() {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t c = {};
    c.unit_id = ADC_UNIT_1;
    c.chan = s_ch_pulse;
    c.atten = ADC_ATTEN_DB_12;
    c.bitwidth = ADC_BITWIDTH_12;
    return adc_cali_create_scheme_curve_fitting(&c, &s_cali) == ESP_OK;
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t c = {};
    c.unit_id = ADC_UNIT_1;
    c.atten = ADC_ATTEN_DB_12;
    c.bitwidth = ADC_BITWIDTH_12;
    return adc_cali_create_scheme_line_fitting(&c, &s_cali) == ESP_OK;
#else
    return false;
#endif
}

bool init(QueueHandle_t windows) {
    s_windows = windows;
    if (!scream::front_init()) LOGE(MOD, "scream front end does not match the exported network");
    s_front.reset();

    adc_unit_t unit;
    if (adc_continuous_io_to_channel(ct::PIN_MIC, &unit, &s_ch_mic) != ESP_OK || unit != ADC_UNIT_1 ||
        adc_continuous_io_to_channel(ct::PIN_PULSE, &unit, &s_ch_pulse) != ESP_OK || unit != ADC_UNIT_1) {
        LOGE(MOD, "GPIO%d / GPIO%d are not ADC1 pins", ct::PIN_MIC, ct::PIN_PULSE);
        return false;
    }
    if (!make_cali()) LOGW(MOD, "no ADC calibration in eFuse: pulse mV approximate");

    adc_continuous_handle_cfg_t hc = {};
    hc.max_store_buf_size = POOL_BYTES;
    hc.conv_frame_size = FRAME_BYTES;
    if (adc_continuous_new_handle(&hc, &s_adc) != ESP_OK) {
        LOGE(MOD, "adc_continuous_new_handle failed");
        return false;
    }
    adc_digi_pattern_config_t pat[ct::MIC_OVERSAMPLE + 1] = {};
    for (int i = 0; i <= ct::MIC_OVERSAMPLE; ++i) {
        const bool mic = i < ct::MIC_OVERSAMPLE;
        pat[i].unit = ADC_UNIT_1;
        pat[i].channel = mic ? s_ch_mic : s_ch_pulse;
        pat[i].atten = mic ? atten_of(ct::MIC_ADC_ATTEN_DB) : ADC_ATTEN_DB_12;
        pat[i].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
    }
    adc_continuous_config_t cc = {};
    cc.pattern_num = ct::MIC_OVERSAMPLE + 1;
    cc.adc_pattern = pat;
    cc.sample_freq_hz = ct::ADC_STREAM_HZ;
    cc.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    cc.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
    adc_continuous_evt_cbs_t cbs = {};
    cbs.on_pool_ovf = on_pool_ovf;
    if (adc_continuous_config(s_adc, &cc) != ESP_OK ||
        adc_continuous_register_event_callbacks(s_adc, &cbs, nullptr) != ESP_OK ||
        adc_continuous_start(s_adc) != ESP_OK) {
        LOGE(MOD, "continuous ADC did not start");
        return false;
    }
    LOGI(MOD, "mic GPIO%d (%u dB, x%ld) + pulse GPIO%d, %lu conversions/s%s", ct::PIN_MIC,
         ct::MIC_ADC_ATTEN_DB, (long)ct::MIC_GAIN, ct::PIN_PULSE, (unsigned long)ct::ADC_STREAM_HZ,
         windows ? "" : " (scream detection off)");
    return true;
}

static int pulse_mv(uint32_t raw_avg) {
    int mv = 0;
    if (s_cali && adc_cali_raw_to_voltage(s_cali, (int)raw_avg, &mv) == ESP_OK) return mv;
    return (int)(raw_avg * 2500 / 4095);   // nominal 12 dB range
}

void task(void*) {
    uint32_t mic_sum = 0, mic_n = 0;
    int32_t  mic_dc = -1;                 // DC tracker, x256 (KY-038 bias set by its screw)
    uint32_t pulse_sum = 0, pulse_n = 0;
    uint32_t last_ovf = 0;
    bool     last_worn = false;

    for (;;) {
        uint32_t n = 0;
        const esp_err_t e = adc_continuous_read(s_adc, s_buf, FRAME_BYTES, &n, 100);
        if (e != ESP_OK) {
            if (e != ESP_ERR_TIMEOUT) LOGW(MOD, "read error %d", (int)e);
            continue;
        }
        const uint32_t now = millis();
        for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= n; i += SOC_ADC_DIGI_RESULT_BYTES) {
            const adc_digi_output_data_t* d = reinterpret_cast<const adc_digi_output_data_t*>(&s_buf[i]);
            const uint32_t ch = d->type2.channel, raw = d->type2.data;

            if (ch == (uint32_t)s_ch_mic) {
                mic_sum += raw;
                if (++mic_n < ct::MIC_OVERSAMPLE) continue;
                const int32_t x = (int32_t)(mic_sum << 8);
                mic_sum = mic_n = 0;
                if (mic_dc < 0) mic_dc = x;
                mic_dc += (x - mic_dc) >> 10;   // ~2 Hz high-pass: removes the bias, keeps the voice
                int32_t s = ((x - mic_dc) * ct::MIC_GAIN) >> 8;
                s = s > 32767 ? 32767 : (s < -32768 ? -32768 : s);
                scream::Window w;
                if (s_windows && s_front.push((int16_t)s, &w)) {
                    // Did our own buzzer sound during this 1 s window? (checked now, at its end)
                    const uint32_t t_end = millis(), last_on = tag::g_shared.buzzer_on_ms.load();
                    w.own_noise = last_on != 0 &&
                                  (uint32_t)(t_end - last_on) < 1000 + ct::SCREAM_BUZZER_GUARD_MS;
                    xQueueOverwrite(s_windows, &w);
                }
            } else if (ch == (uint32_t)s_ch_pulse) {
                pulse_sum += raw;
                if (++pulse_n < ct::PULSE_AVG_READS) continue;
                const int mv = pulse_mv(pulse_sum / pulse_n);
                pulse_sum = pulse_n = 0;
                s_pulse.add_sample((uint16_t)(mv < 0 ? 0 : mv), now);
                const bool worn = s_pulse.worn();
                tag::g_shared.worn.store(worn ? 1 : 0);
                tag::g_shared.bpm.store(s_pulse.bpm(tag::g_shared.activity_mg.load(), now));
                tag::g_shared.pulse_dc_mv.store(s_pulse.dc_mv());
                tag::g_shared.pulse_ac_mv.store(s_pulse.ac_pp_mv());
                if (worn != last_worn) {
                    last_worn = worn;
                    LOGI("SENSE", "bracelet %s (DC %u mV, AC %u mV p-p)", worn ? "worn" : "NOT worn",
                         s_pulse.dc_mv(), s_pulse.ac_pp_mv());
                }
            }
        }
        if (s_overflows != last_ovf) {
            last_ovf = s_overflows;
            LOGW(MOD, "ADC pool overflow (%lu so far): audio gap", (unsigned long)last_ovf);
        }
    }
}

}  // namespace adc_stream
