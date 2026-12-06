// =============================================================================
//  screens.h  -  What the 16x2 LCD shows (pure text composition)
// -----------------------------------------------------------------------------
//  HD44780 has no diacritics: ASCII only.
//
//  Situation           Row 1               Row 2
//  boot                Conectare...
//  normal              TAG1 OK   CEN OK    Fara alarme
//  R2                  R2 Ion-Depozit      Cadere       12s
//  R3 immobile         R3 Ion-Depozit      Imobil       25s
//  R3 SOS              R3 Ion-Depozit      SOS           5s
//  R3 tag lost         R3 Ion-Depozit      Pierdut       9s
//  confirmed           R3 Ion-Depozit      Confirmat - vin
//  not worn at FALL    R2 Ion-Depozit      Bratara cazuta?   (alternates with Cadere)
//  tag lost            TAG1 PIERDUT        ultim semnal 8s
//  central lost        CENTRAL OFFLINE     verificati        (alternates with an alarm)
//  last event (5 s)    Ultim R3 SOS        acum 3m
//  Several alarms: the one with the highest level is shown.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "model/alarm_store.h"

namespace screens {

constexpr uint8_t COLS = cfg::rx::LCD_COLS;

struct Lines {
    char row[2][COLS + 1];
};

struct Inputs {
    uint32_t                now;
    bool                    central_ever_seen;
    bool                    central_online;
    const store::Alarm*     top;          // nullptr: no alarm
    const store::TagView*   tag;          // first tag (demo: TAG1)
    uint8_t                 tags_online;
    bool                    show_last;    // short press without alarm
    const store::LastEvent* last;
};

void compose(const Inputs& in, Lines& out);

// "12s" (< 100 s), "5m" (< 100 min), "2h"
void format_age(uint32_t ms, char* buf, size_t n);

}  // namespace screens
