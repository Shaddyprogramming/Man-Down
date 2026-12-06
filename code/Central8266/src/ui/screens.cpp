// =============================================================================
//  screens.cpp
// =============================================================================
#include "screens.h"

#include <stdio.h>
#include <string.h>

namespace screens {

using namespace proto;
namespace cr = cfg::rx;

static constexpr uint32_t S = 1000;
// Scratch size for composed text; set_row() truncates to the 16 visible columns.
static constexpr size_t TXT = 40;
static constexpr uint32_t SECONDS_LIMIT = 100;   // below: "NNs"
static constexpr uint32_t MINUTES_LIMIT = 100;   // below: "NNm", above: "Nh"

void format_age(uint32_t ms, char* buf, size_t n) {
    const uint32_t s = ms / S;
    if (s < SECONDS_LIMIT) snprintf(buf, n, "%lus", (unsigned long)s);
    else if (s / 60 < MINUTES_LIMIT) snprintf(buf, n, "%lum", (unsigned long)(s / 60));
    else snprintf(buf, n, "%luh", (unsigned long)(s / 3600));
}

static void set_row(Lines& l, int r, const char* text) {
    snprintf(l.row[r], sizeof(l.row[r]), "%-16.16s", text);
}

// Left text + right-aligned text on one row (the left part is truncated).
static void set_row_lr(Lines& l, int r, const char* left, const char* right) {
    const size_t rl = strlen(right);
    const int room = (int)COLS - (int)rl - 1;
    char buf[TXT];
    snprintf(buf, sizeof(buf), "%-*.*s %s", room, room, left, right);
    set_row(l, r, buf);
}

static const char* cause_label(uint8_t cause) {
    switch (cause) {
        case REASON_FALL:     return "Cadere";
        case REASON_IMMOBILE: return "Imobil";
        case REASON_SOS:      return "SOS";
        case REASON_TAG_LOST: return "Pierdut";
        case REASON_SCREAM:   return "Tipat";
        default:              return "Alarma";
    }
}

static bool alternate(uint32_t now) { return (now / cr::SCREEN_ALTERNATE_MS) % 2 == 1; }

static void alarm_screen(const Inputs& in, Lines& out) {
    const store::Alarm& a = *in.top;
    char r1[TXT];
    snprintf(r1, sizeof(r1), "R%u %s-%s", a.level, a.name, a.zone);
    set_row(out, 0, r1);

    if (a.resolve_sent) {
        set_row(out, 1, "Rezolvare...");
    } else if (a.acked()) {
        set_row(out, 1, "Confirmat - vin");
    } else if (a.cause() == REASON_FALL && a.not_worn() && alternate(in.now)) {
        set_row(out, 1, "Bratara cazuta?");
    } else {
        char age[8];
        format_age(in.now - a.t_origin, age, sizeof(age));
        set_row_lr(out, 1, cause_label(a.cause()), age);
    }
}

void compose(const Inputs& in, Lines& out) {
    if (!in.central_ever_seen) {
        set_row(out, 0, "Conectare...");
        set_row(out, 1, "");
        return;
    }

    if (!in.central_online && (!in.top || alternate(in.now))) {
        set_row(out, 0, "CENTRAL OFFLINE");
        set_row(out, 1, "verificati");
        return;
    }

    if (in.top) {
        alarm_screen(in, out);
        return;
    }

    if (in.show_last) {
        if (in.last && in.last->valid) {
            char r1[TXT], age[8], r2[TXT];
            snprintf(r1, sizeof(r1), "Ultim R%u %s", in.last->level, cause_label(in.last->cause));
            format_age(in.now - in.last->t_origin, age, sizeof(age));
            snprintf(r2, sizeof(r2), "acum %s", age);
            set_row(out, 0, r1);
            set_row(out, 1, r2);
        } else {
            set_row(out, 0, "Niciun eveniment");
            set_row(out, 1, "");
        }
        return;
    }

    const store::TagView* t = in.tag;
    if (cfg::NUM_TAGS == 1 && t && t->known && !t->online) {
        char r1[TXT], r2[TXT], age[8];
        snprintf(r1, sizeof(r1), "TAG%u PIERDUT", t->id);
        if (t->never_seen) {
            snprintf(r2, sizeof(r2), "ultim semnal --");
        } else {
            format_age(in.now - t->t_last_seen, age, sizeof(age));
            snprintf(r2, sizeof(r2), "ultim semnal %s", age);
        }
        set_row(out, 0, r1);
        set_row(out, 1, r2);
        return;
    }

    char left[TXT];
    if (cfg::NUM_TAGS == 1) {
        const char* st = (!t || !t->known) ? "--" : "OK";
        snprintf(left, sizeof(left), "TAG%u %s", t ? t->id : cfg::TAGS[0].id, st);
    } else {
        snprintf(left, sizeof(left), "TAGS %u/%u", in.tags_online, (unsigned)cfg::NUM_TAGS);
    }
    set_row_lr(out, 0, left, "CEN OK");
    set_row(out, 1, (t && t->known && t->level == R1_INFO) ? "R1 nepurtata" : "Fara alarme");
}

}  // namespace screens
