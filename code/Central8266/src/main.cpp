// =============================================================================
//  Man-down demo - RECEIVER (NodeMCU ESP8266)
// -----------------------------------------------------------------------------
//  The supervisor's interface: shows who, where and for how long on the LCD,
//  makes noise proportional to the level and sends the confirmation back.
//
//  No FreeRTOS on the ESP8266: everything runs in a non-blocking loop() with
//  millis(). No single operation may take more than 10 ms (Wi-Fi stack and
//  software watchdog), hence the budgeted LCD renderer.
//
//  Module map (src/):
//    comm/   ESP-NOW radio + ring buffer, central_link (QoS, HB, HELLO, Last Will)
//            env receptor_central: central_node.cpp instead = this board IS the
//            central (risk engine from common/risk, no SD card)
//    model/  alarm store (alarms, tag states, last event)
//    ui/     screen texts, LCD diff renderer, buzzer + LEDs
//    app/    glue: messages -> store -> UI, supervisor button
//  Shared with the other boards: ../common
// =============================================================================
#include <Arduino.h>
#include <ESP8266WiFi.h>

#include "app/receiver_app.h"
#include "button_logic.h"
#include "comm/central_link.h"
#include "config.h"
#include "identity.h"
#include "log.h"
#include "ui/lcd_view.h"

namespace cr = cfg::rx;
static const char* MOD = "BOOT";

static LcdView     s_lcd;
static TextView*   s_view = nullptr;   // the LCD, if it answered
static ButtonLogic s_button;
static uint32_t    s_last_stats = 0;
static uint32_t    s_slow_loops = 0;
static uint32_t    s_max_loop_us = 0;

static bool button_raw() { return digitalRead(cr::PIN_BUTTON) == LOW; }

// Wiring check: prints every debounced level change of the button pin with
// its own millis() debounce, independent of ButtonLogic.
static bool     s_pin_level = false;   // debounced: true = LOW = pressed
static bool     s_pin_cand  = false;
static uint32_t s_pin_since = 0;
static void watch_button_pin(uint32_t now) {
    const bool raw = button_raw();
    if (raw != s_pin_cand) {
        s_pin_cand  = raw;
        s_pin_since = now;
    } else if (raw != s_pin_level && now - s_pin_since >= cr::BUTTON_DEBOUNCE_MS) {
        s_pin_level = raw;
        LOGI(MOD, "button pin D3 %s", raw ? "LOW = pressed" : "HIGH = released");
    }
}

void setup() {
    // 1. Buzzer silent before anything else.
    const uint8_t buzzer_off = cr::BUZZER_ACTIVE_LOW ? HIGH : LOW;
    digitalWrite(cr::PIN_BUZZER, buzzer_off);
    pinMode(cr::PIN_BUZZER, OUTPUT);
    digitalWrite(cr::PIN_BUZZER, buzzer_off);

    Serial.begin(cr::SERIAL_BAUD);
#if RX_AS_CENTRAL
    static const char* ROLE = "CENTRAL+RECEIVER";
    static const uint8_t* MY_MAC = cfg::MAC_CENTRAL;   // the bracelet talks to NODE_CENTRAL
#else
    static const char* ROLE = "RECEIVER";
    static const uint8_t* MY_MAC = cfg::MAC_RECEIVER;
#endif
    LOGI(MOD, "man-down %s fw %s", ROLE, FW_VERSION);
    pinMode(cr::PIN_BUTTON, INPUT_PULLUP);

    // 2. LCD, ESP-NOW and the central peer.
    // LCD only (the OLED driver is left out of the build: see platformio.ini)
    if (s_lcd.begin()) s_view = &s_lcd;
    else LOGE(MOD, "no LCD on I2C (0x27/0x3F): the central works without a screen");
    if (s_view) s_view->show_now("Conectare...", "");
    const uint32_t now = millis();
    app::begin(s_view, now);
    s_button.begin(button_raw(), now, cr::BUTTON_DEBOUNCE_MS, cr::LONG_PRESS_MS);
    s_pin_level = s_pin_cand = button_raw();
    s_pin_since = now;
    LOGI(MOD, "button pin D3 at boot: %s", s_pin_level ? "LOW (pressed? check the wiring)" : "HIGH (released, OK)");

    // 3. HELLO is sent by central_link::begin(); "Conectare..." stays until
    //    the first central heartbeat. 4. The central answers with retained
    //    STATE + ALARM, so a reset during an alarm does not lose it.
    if (!central_link::begin(app::on_message, app::on_link)) LOGE(MOD, "radio init failed");

    uint8_t mac[6];
    WiFi.macAddress(mac);
    identity::check(ROLE, MY_MAC, mac);
    LOGI(MOD, "ready, free heap %u B", ESP.getFreeHeap());
}

void loop() {
    const uint32_t t0 = micros();
    const uint32_t now = millis();

    central_link::poll(now);

    watch_button_pin(now);
    const ButtonLogic::Event ev = s_button.update(button_raw(), now);
    if (ev != ButtonLogic::NONE) {
        static const char* const EV_NAME[] = {"none", "PRESSED", "SHORT (vin)", "LONG (rezolvat)"};
        LOGI(MOD, "button %s", EV_NAME[ev]);
        app::on_button(ev, now);
    }

    app::update(now);
    if (s_view) s_view->service(cr::LCD_MAX_OPS_PER_LOOP);

    const uint32_t dt = micros() - t0;
    if (dt > s_max_loop_us) s_max_loop_us = dt;
    if (dt > cr::LOOP_BUDGET_WARN_US) s_slow_loops++;

    if (now - s_last_stats >= cr::STATS_PERIOD_MS) {
        s_last_stats = now;
        central_link::print_stats();
        LOGI(MOD, "loop max %lu us, %lu pass(es) over %lu us, heap %u B", (unsigned long)s_max_loop_us,
             (unsigned long)s_slow_loops, (unsigned long)cr::LOOP_BUDGET_WARN_US, ESP.getFreeHeap());
        s_max_loop_us = 0;
    }
}
