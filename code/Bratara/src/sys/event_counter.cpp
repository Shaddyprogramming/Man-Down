// =============================================================================
//  event_counter.cpp
// =============================================================================
#include "event_counter.h"

#include <Preferences.h>

#include "log.h"

namespace event_counter {

static const char* MOD  = "EVID";
static const char* NS   = "tag";
static const char* KEY  = "evid";
static uint16_t    s_last = 0;

void begin() {
    Preferences p;
    if (p.begin(NS, true)) {
        s_last = p.getUShort(KEY, 0);
        p.end();
    }
    LOGI(MOD, "last event id %u", s_last);
}

uint16_t next() {
    uint16_t id = (uint16_t)(s_last + 1);
    if (id == 0) id = 1;
    s_last = id;
    Preferences p;
    if (p.begin(NS, false)) {
        p.putUShort(KEY, id);
        p.end();
    } else {
        LOGW(MOD, "NVS write failed");
    }
    return id;
}

uint16_t last() { return s_last; }

}  // namespace event_counter
