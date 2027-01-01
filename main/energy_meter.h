#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "jsy_mk333g.h"
#ifdef __cplusplus
extern "C" {
#endif

#define EM_STALE_MS 10000   /* readings older than this are no longer valid */

typedef struct {
    jsy_measurements_t data;                 /* last GOOD reading, possibly old: check valid */
    bool               has_data;             /* true once any read has succeeded */
    bool               valid;                /* data is fresh (age_ms <= EM_STALE_MS) */
    bool               mains_present;        /* does the last good reading look like real mains? */
    bool               direction_known;      /* meter reports power direction */
    bool               exporting;            /* total active power flows to the grid */
    uint8_t            phase_export_mask;    /* bit0..2 = phase A..C exporting */
    jsy_status_t       last_status;          /* outcome of the most recent poll */
    uint32_t           ok_count;
    uint32_t           fail_count;
    uint32_t           consecutive_failures;
    uint32_t           age_ms;               /* ms since the last good reading */
} energy_meter_snapshot_t;

esp_err_t energy_meter_start(void);                       /* power, UART, start polling */
bool      energy_meter_get(energy_meter_snapshot_t *out); /* thread-safe copy */

#ifdef __cplusplus
}
#endif