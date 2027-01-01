/**
 * @file ocpp_profiles.h
 * @brief OCPP 1.6 charging-profile store and limit calculation.
 *
 * Plain C with no ESP-IDF dependencies so it can be unit-tested on a PC
 * (see test/host). Not thread-safe: the caller holds its own lock.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OCPP_MAX_PROFILES     8
#define OCPP_MAX_PERIODS      24
#define OCPP_MAX_STACK_LEVEL  7
#define OCPP_NOMINAL_VOLTS    230.0f

typedef enum {
    OCPP_PURPOSE_CP_MAX = 0,   /* ChargePointMaxProfile */
    OCPP_PURPOSE_TX_DEFAULT,   /* TxDefaultProfile */
    OCPP_PURPOSE_TX,           /* TxProfile */
} ocpp_purpose_t;

typedef enum {
    OCPP_KIND_ABSOLUTE = 0,
    OCPP_KIND_RECURRING,
    OCPP_KIND_RELATIVE,
} ocpp_kind_t;

typedef struct {
    int32_t start_s;           /* seconds from the start of the schedule */
    float   limit;             /* in the profile's rate unit */
    uint8_t phases;
} ocpp_period_t;

typedef struct {
    bool           used;
    int32_t        id;
    int            connector_id;
    int            stack_level;
    ocpp_purpose_t purpose;
    ocpp_kind_t    kind;
    bool           unit_watts;     /* false = amps */
    int32_t        tx_id;          /* TxProfile only; 0 = whichever transaction is active */
    int64_t        valid_from;     /* epoch seconds, 0 = not set */
    int64_t        valid_to;       /* epoch seconds, 0 = not set */
    int64_t        start_schedule; /* epoch seconds, 0 = not set */
    int64_t        received_at;    /* epoch seconds */
    int32_t        duration_s;     /* 0 = no end */
    int32_t        recurrence_s;   /* 86400 or 604800 when kind is RECURRING */
    uint8_t        period_count;
    ocpp_period_t  periods[OCPP_MAX_PERIODS];
} ocpp_profile_t;

typedef struct {
    ocpp_profile_t items[OCPP_MAX_PROFILES];
} ocpp_profile_store_t;

/* Charging session as seen by the limit calculation */
typedef struct {
    bool    active;
    int32_t tx_id;       /* 0 until the CSMS has assigned one */
    int64_t started_at;  /* epoch seconds */
} ocpp_session_t;

typedef struct {
    bool    active;      /* false = no profile applies, so no limit */
    float   amps;        /* per phase */
    float   watts;       /* total */
    uint8_t phases;
} ocpp_limit_t;

bool ocpp_profile_is_valid(const ocpp_profile_t *p);

/* Adds or replaces a profile. Returns false if it is invalid or the store is full. */
bool ocpp_profiles_set(ocpp_profile_store_t *s, const ocpp_profile_t *p);

/* Any filter may be NULL. When id is given the other filters are ignored (OCPP 1.6, 5.16). */
int  ocpp_profiles_clear(ocpp_profile_store_t *s, const int32_t *id, const int *connector_id,
                         const ocpp_purpose_t *purpose, const int *stack_level);

/* Limit in force at epoch second `now`. site_phases is 1 or 3. */
ocpp_limit_t ocpp_profiles_limit_at(const ocpp_profile_store_t *s, const ocpp_session_t *tx,
                                    int64_t now, uint8_t site_phases);

/* Parses ISO 8601 ("2026-01-02T03:04:05[.fff][Z|+hh:mm]") to epoch seconds; 0 on error. */
int64_t ocpp_parse_iso8601(const char *s);

#ifdef __cplusplus
}
#endif
