/**
 * @file ocpp_profiles.c
 * @brief OCPP 1.6 charging-profile store and limit calculation.
 */
#include "ocpp_profiles.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

bool ocpp_profile_is_valid(const ocpp_profile_t *p)
{
    if (!p || p->period_count == 0 || p->period_count > OCPP_MAX_PERIODS) return false;
    if (p->stack_level < 0 || p->stack_level > OCPP_MAX_STACK_LEVEL) return false;
    if (p->connector_id < 0 || p->duration_s < 0) return false;
    if (p->purpose == OCPP_PURPOSE_CP_MAX && p->connector_id != 0) return false;
    if (p->purpose == OCPP_PURPOSE_CP_MAX && p->kind == OCPP_KIND_RELATIVE) return false;
    if (p->purpose == OCPP_PURPOSE_TX && p->connector_id == 0) return false;
    if (p->kind == OCPP_KIND_RECURRING && (p->recurrence_s <= 0 || p->start_schedule == 0)) return false;
    if (p->periods[0].start_s != 0) return false;

    for (int i = 0; i < p->period_count; i++) {
        if (!isfinite(p->periods[i].limit) || p->periods[i].limit < 0.0f) return false;
        if (p->periods[i].phases < 1 || p->periods[i].phases > 3) return false;
        if (i > 0 && p->periods[i].start_s <= p->periods[i - 1].start_s) return false;
    }
    return true;
}

bool ocpp_profiles_set(ocpp_profile_store_t *s, const ocpp_profile_t *p)
{
    if (!s || !ocpp_profile_is_valid(p)) return false;

    int slot = -1;
    for (int i = 0; i < OCPP_MAX_PROFILES; i++) {
        ocpp_profile_t *e = &s->items[i];
        if (!e->used) continue;
        /* Same id, or same purpose + stack level on the same connector, replaces the old one */
        if (e->id == p->id ||
            (e->purpose == p->purpose && e->stack_level == p->stack_level &&
             e->connector_id == p->connector_id)) {
            e->used = false;
            if (slot < 0) slot = i;
        }
    }
    for (int i = 0; slot < 0 && i < OCPP_MAX_PROFILES; i++) {
        if (!s->items[i].used) slot = i;
    }
    if (slot < 0) return false;

    s->items[slot] = *p;
    s->items[slot].used = true;
    return true;
}

int ocpp_profiles_clear(ocpp_profile_store_t *s, const int32_t *id, const int *connector_id,
                        const ocpp_purpose_t *purpose, const int *stack_level)
{
    int cleared = 0;
    for (int i = 0; i < OCPP_MAX_PROFILES; i++) {
        ocpp_profile_t *e = &s->items[i];
        if (!e->used) continue;
        bool match;
        if (id) {
            match = (e->id == *id);
        } else {
            match = (!connector_id || e->connector_id == *connector_id) &&
                    (!purpose || e->purpose == *purpose) &&
                    (!stack_level || e->stack_level == *stack_level);
        }
        if (match) {
            e->used = false;
            cleared++;
        }
    }
    return cleared;
}

/* Period of `p` in force at `now`, or NULL when the profile does not apply */
static const ocpp_period_t *active_period(const ocpp_profile_t *p, const ocpp_session_t *tx, int64_t now)
{
    if (p->valid_from && now < p->valid_from) return NULL;
    if (p->valid_to && now >= p->valid_to) return NULL;

    int64_t start;
    if (p->kind == OCPP_KIND_RELATIVE || p->start_schedule == 0) {
        /* Relative to the start of charging; before that, to when the profile arrived */
        start = tx->active ? tx->started_at : p->received_at;
    } else {
        start = p->start_schedule;
    }

    int64_t elapsed = now - start;
    if (elapsed < 0) return NULL;
    if (p->kind == OCPP_KIND_RECURRING) elapsed %= p->recurrence_s;
    if (p->duration_s > 0 && elapsed >= p->duration_s) return NULL;

    const ocpp_period_t *cur = NULL;
    for (int i = 0; i < p->period_count; i++) {
        if (p->periods[i].start_s > elapsed) break;
        cur = &p->periods[i];
    }
    return cur;
}

/* Highest stack level wins within one purpose */
static ocpp_limit_t limit_for_purpose(const ocpp_profile_store_t *s, ocpp_purpose_t purpose,
                                      const ocpp_session_t *tx, int64_t now, uint8_t site_phases)
{
    ocpp_limit_t out = {0};
    int best_level = -1;
    int best_connector = -1;

    for (int i = 0; i < OCPP_MAX_PROFILES; i++) {
        const ocpp_profile_t *p = &s->items[i];
        if (!p->used || p->purpose != purpose) continue;
        if (purpose == OCPP_PURPOSE_TX) {
            if (!tx->active) continue;
            if (p->tx_id != 0 && p->tx_id != tx->tx_id) continue;
        }
        /* On equal stack level a connector-specific default beats the connector-0 one */
        if (p->stack_level < best_level ||
            (p->stack_level == best_level && p->connector_id <= best_connector)) continue;

        const ocpp_period_t *per = active_period(p, tx, now);
        if (!per) continue;

        best_level     = p->stack_level;
        best_connector = p->connector_id;
        out.active     = true;
        out.phases     = per->phases < site_phases ? per->phases : site_phases;
        if (p->unit_watts) {
            out.watts = per->limit;
            out.amps  = per->limit / (OCPP_NOMINAL_VOLTS * (float)out.phases);
        } else {
            out.amps  = per->limit;
            out.watts = per->limit * OCPP_NOMINAL_VOLTS * (float)out.phases;
        }
    }
    return out;
}

ocpp_limit_t ocpp_profiles_limit_at(const ocpp_profile_store_t *s, const ocpp_session_t *tx,
                                    int64_t now, uint8_t site_phases)
{
    if (site_phases != 1) site_phases = 3;

    ocpp_limit_t cp = limit_for_purpose(s, OCPP_PURPOSE_CP_MAX, tx, now, site_phases);
    ocpp_limit_t t  = limit_for_purpose(s, OCPP_PURPOSE_TX, tx, now, site_phases);
    if (!t.active) t = limit_for_purpose(s, OCPP_PURPOSE_TX_DEFAULT, tx, now, site_phases);

    if (!cp.active) return t;
    if (!t.active)  return cp;

    /* Both apply: take the tighter value of each quantity */
    ocpp_limit_t out = t;
    out.phases = cp.phases < t.phases ? cp.phases : t.phases;
    out.amps   = fminf(cp.amps, t.amps);
    out.watts  = fminf(fminf(cp.watts, t.watts), out.amps * OCPP_NOMINAL_VOLTS * (float)out.phases);
    return out;
}

/* Days since 1970-01-01 for a proleptic Gregorian date */
static int64_t days_from_civil(int y, int m, int d)
{
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    int yoe = (int)(y - era * 400);
    int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

int64_t ocpp_parse_iso8601(const char *s)
{
    int y, mo, d, h, mi, sec, n = 0;
    if (!s || sscanf(s, "%4d-%2d-%2dT%2d:%2d:%2d%n", &y, &mo, &d, &h, &mi, &sec, &n) != 6) return 0;
    if (mo < 1 || mo > 12 || d < 1 || d > 31 || h < 0 || h > 23 || mi < 0 || mi > 59 || sec < 0 || sec > 60) return 0;

    const char *p = s + n;
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') p++;
    }
    int64_t t = days_from_civil(y, mo, d) * 86400 + h * 3600 + mi * 60 + sec;
    if (*p == '+' || *p == '-') {
        int oh = 0, om = 0;
        if (sscanf(p + 1, "%2d:%2d", &oh, &om) != 2 && sscanf(p + 1, "%2d%2d", &oh, &om) != 2) return 0;
        int64_t off = oh * 3600 + om * 60;
        t += (*p == '+') ? -off : off;
    }
    return t;
}
