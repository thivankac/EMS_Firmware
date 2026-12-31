/**
 * @file meter_log.c
 * @brief SPIFFS CSV logger (/spiffs/meter.csv with 1.5 MB rotation to meter_prev.csv)
 *        and 400-day persistent daily energy rollup (/spiffs/energy_daily.csv).
 */
#include "meter_log.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <ClavdaOTA.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#define LOG_FILE_PATH   "/spiffs/meter.csv"
#define LOG_BAK_PATH    "/spiffs/meter_prev.csv"
#define LOG_MAX_BYTES   (1536UL * 1024UL) /* 1.5 MB active + 1.5 MB prev = 3 MB max inside SPIFFS */

static const char *TAG = "meter_log";

static const char *CSV_HEADER =
    "Timestamp,Uptime_s,Va_V,Vb_V,Vc_V,Ia_A,Ib_A,Ic_A,Power_W,Energy_kWh,Freq_Hz,PF\n";

static SemaphoreHandle_t s_lock;
static bool     s_mounted = false;
static bool     s_enabled = true;
static uint32_t s_rows_written = 0;

/* Persistent daily energy rollup state (YYYY-MM-DD,start_kwh,end_kwh,peak_w) */
#define ENERGY_MAX_DAYS 400
static char     s_day_date[12] = {0};
static float    s_day_start_kwh = 0.0f;
static float    s_day_end_kwh   = 0.0f;
static uint32_t s_day_peak_w    = 0;
static uint32_t s_day_last_flush_s = 0;

static void flush_daily_energy_locked(void)
{
    if (s_day_date[0] == '\0') return;

    typedef struct {
        char date[12];
        float start_kwh;
        float end_kwh;
        uint32_t peak_w;
    } day_rec_t;

    day_rec_t *recs = (day_rec_t *)calloc(ENERGY_MAX_DAYS, sizeof(day_rec_t));
    if (!recs) return;

    int count = 0;
    bool updated = false;
    FILE *f = fopen(ENERGY_DAILY_CSV_PATH, "r");
    if (f) {
        char line[96];
        while (fgets(line, sizeof(line), f)) {
            char d[12] = {0};
            float sk = 0, ek = 0;
            unsigned long pw = 0;
            if (sscanf(line, "%11[^,],%f,%f,%lu", d, &sk, &ek, &pw) == 4 && strlen(d) == 10) {
                if (strcmp(d, s_day_date) == 0) {
                    sk = s_day_start_kwh;
                    ek = s_day_end_kwh;
                    pw = (unsigned long)s_day_peak_w;
                    updated = true;
                }
                if (count < ENERGY_MAX_DAYS) {
                    strncpy(recs[count].date, d, sizeof(recs[count].date) - 1);
                    recs[count].start_kwh = sk;
                    recs[count].end_kwh   = ek;
                    recs[count].peak_w    = (uint32_t)pw;
                    count++;
                }
            }
        }
        fclose(f);
    }

    if (!updated) {
        if (count >= ENERGY_MAX_DAYS) {
            memmove(&recs[0], &recs[1], (ENERGY_MAX_DAYS - 1) * sizeof(day_rec_t));
            count = ENERGY_MAX_DAYS - 1;
        }
        strncpy(recs[count].date, s_day_date, sizeof(recs[count].date) - 1);
        recs[count].start_kwh = s_day_start_kwh;
        recs[count].end_kwh   = s_day_end_kwh;
        recs[count].peak_w    = s_day_peak_w;
        count++;
    }

    FILE *out = fopen(ENERGY_DAILY_CSV_PATH, "w");
    if (out) {
        fputs("Date,Start_kWh,End_kWh,Peak_W\n", out);
        for (int i = 0; i < count; i++) {
            fprintf(out, "%s,%.2f,%.2f,%lu\n",
                    recs[i].date, recs[i].start_kwh, recs[i].end_kwh,
                    (unsigned long)recs[i].peak_w);
        }
        fclose(out);
    }
    free(recs);
}

static void update_daily_energy_locked(uint32_t uptime_s, const char *today, const energy_meter_snapshot_t *jsy)
{
    if (!today || strlen(today) != 10) return;

    if (strcmp(s_day_date, today) != 0) {
        /* Flush previous day before switching */
        if (s_day_date[0] != '\0') {
            flush_daily_energy_locked();
        }
        strncpy(s_day_date, today, sizeof(s_day_date) - 1);
        s_day_date[sizeof(s_day_date) - 1] = '\0';
        s_day_start_kwh = jsy->data.total_energy_kwh;
        s_day_end_kwh   = jsy->data.total_energy_kwh;
        s_day_peak_w    = jsy->data.total_active_power_w;

        /* Restore today's existing start_kwh/peak_w if we rebooted today */
        FILE *f = fopen(ENERGY_DAILY_CSV_PATH, "r");
        if (f) {
            char line[96];
            while (fgets(line, sizeof(line), f)) {
                char d[12] = {0};
                float sk = 0, ek = 0;
                unsigned long pw = 0;
                if (sscanf(line, "%11[^,],%f,%f,%lu", d, &sk, &ek, &pw) == 4 &&
                    strcmp(d, today) == 0) {
                    if (jsy->data.total_energy_kwh >= sk) {
                        s_day_start_kwh = sk;
                    }
                    if ((uint32_t)pw > s_day_peak_w) {
                        s_day_peak_w = (uint32_t)pw;
                    }
                    break;
                }
            }
            fclose(f);
        }
        flush_daily_energy_locked();
        s_day_last_flush_s = uptime_s;
        return;
    }

    if (jsy->data.total_energy_kwh < s_day_start_kwh) {
        s_day_start_kwh = jsy->data.total_energy_kwh;
    }
    s_day_end_kwh = jsy->data.total_energy_kwh;
    if (jsy->data.total_active_power_w > s_day_peak_w) {
        s_day_peak_w = jsy->data.total_active_power_w;
    }

    if (uptime_s - s_day_last_flush_s >= 900U) { /* Flush every 15 min to reduce flash wear */
        flush_daily_energy_locked();
        s_day_last_flush_s = uptime_s;
    }
}

/* RAM batch buffer for meter.csv (flushed every 60s or when full) */
static char     s_csv_buf[1536];
static size_t   s_csv_buf_len = 0;
static uint32_t s_csv_last_flush_s = 0;

static esp_err_t write_header_if_empty(void);

static void flush_csv_buf_locked(void)
{
    if (s_csv_buf_len == 0) return;

    struct stat st;
    if (stat(LOG_FILE_PATH, &st) == 0 && (size_t)st.st_size >= LOG_MAX_BYTES) {
        remove(LOG_BAK_PATH);
        rename(LOG_FILE_PATH, LOG_BAK_PATH);
        write_header_if_empty();
        ESP_LOGI(TAG, "CSV rotated at %lu bytes -> meter_prev.csv", (unsigned long)LOG_MAX_BYTES);
    }

    FILE *f = fopen(LOG_FILE_PATH, "a");
    if (f) {
        fwrite(s_csv_buf, 1, s_csv_buf_len, f);
        fclose(f);
    }
    s_csv_buf_len = 0;
}

static esp_err_t write_header_if_empty(void)
{
    struct stat st;
    if (stat(LOG_FILE_PATH, &st) == 0 && st.st_size > 0) {
        FILE *chk = fopen(LOG_FILE_PATH, "r");
        if (chk) {
            char hdr[64] = {0};
            bool has_ts = (fgets(hdr, sizeof(hdr), chk) && strncmp(hdr, "Timestamp,", 10) == 0);
            fclose(chk);
            if (has_ts) {
                return ESP_OK;
            }
            /* Old header schema: recreate with new header */
            remove(LOG_FILE_PATH);
        }
    }
    FILE *f = fopen(LOG_FILE_PATH, "w");
    if (!f) {
        return ESP_FAIL;
    }
    fputs(CSV_HEADER, f);
    fclose(f);
    return ESP_OK;
}

esp_err_t meter_log_init(void)
{
    if (s_mounted) {
        return ESP_OK;
    }

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        return ESP_ERR_NO_MEM;
    }

    esp_vfs_spiffs_conf_t conf = {
        .base_path              = "/spiffs",
        .partition_label        = "storage",
        .max_files              = 6,
        .format_if_mount_failed = true,
    };

    esp_err_t err = esp_vfs_spiffs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPIFFS mount failed: %s", esp_err_to_name(err));
        return err;
    }

    size_t total = 0, used = 0;
    if (esp_spiffs_info("storage", &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "SPIFFS mounted: %u / %u KB used",
                 (unsigned)(used / 1024), (unsigned)(total / 1024));
    }

    s_mounted = true;
    return write_header_if_empty();
}

void meter_log_set_enabled(bool en)
{
    s_enabled = en;
}

bool meter_log_is_enabled(void)
{
    return s_enabled;
}

void meter_log_append(uint32_t uptime_s, const energy_meter_snapshot_t *jsy)
{
    if (!s_mounted || !s_enabled || !jsy || !jsy->valid) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);

    time_t now = time(NULL);
    struct tm tm_info;
    localtime_r(&now, &tm_info);
    bool synced = (tm_info.tm_year + 1900 >= 2024);

    char ts[24];
    if (synced) {
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_info);
    } else {
        snprintf(ts, sizeof(ts), "up %lus", (unsigned long)uptime_s);
    }

    char row[140];
    int n = snprintf(row, sizeof(row),
                     "%s,%lu,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%lu,%.2f,%.2f,%.2f\n",
                     ts,
                     (unsigned long)uptime_s,
                     jsy->data.voltage_a,
                     jsy->data.voltage_b,
                     jsy->data.voltage_c,
                     jsy->data.current_a,
                     jsy->data.current_b,
                     jsy->data.current_c,
                     (unsigned long)jsy->data.total_active_power_w,
                     jsy->data.total_energy_kwh,
                     jsy->data.voltage_frequency,
                     jsy->data.power_factor_total);

    if (n > 0 && (size_t)n < sizeof(row)) {
        if (s_csv_buf_len + (size_t)n >= sizeof(s_csv_buf)) {
            flush_csv_buf_locked();
            s_csv_last_flush_s = uptime_s;
        }
        memcpy(s_csv_buf + s_csv_buf_len, row, (size_t)n);
        s_csv_buf_len += (size_t)n;
        s_rows_written++;
        if (uptime_s - s_csv_last_flush_s >= 60U) {
            flush_csv_buf_locked();
            s_csv_last_flush_s = uptime_s;
        }
    }

    if (synced) {
        char today[12];
        strftime(today, sizeof(today), "%Y-%m-%d", &tm_info);
        update_daily_energy_locked(uptime_s, today, jsy);
    }

    xSemaphoreGive(s_lock);
}

void meter_log_flush(void)
{
    if (!s_mounted) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    flush_csv_buf_locked();
    flush_daily_energy_locked();
    xSemaphoreGive(s_lock);
}

void meter_log_get_stats(size_t *out_bytes, uint32_t *out_rows)
{
    size_t bytes = 0;
    uint32_t rows = s_rows_written;
    if (s_mounted) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        struct stat st;
        if (stat(LOG_FILE_PATH, &st) == 0) {
            bytes = (size_t)st.st_size;
        }
        xSemaphoreGive(s_lock);
    }
    if (out_bytes) *out_bytes = bytes;
    if (out_rows)  *out_rows  = rows;
}

esp_err_t meter_log_clear(void)
{
    if (!s_mounted) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_csv_buf_len = 0;
    remove(LOG_FILE_PATH);
    remove(LOG_BAK_PATH);
    s_rows_written = 0;
    esp_err_t err = write_header_if_empty();
    xSemaphoreGive(s_lock);
    return err;
}

void meter_log_get_energy_totals(float *out_today, float *out_week,
                                 float *out_month, float *out_year,
                                 energy_day_summary_t *out_days,
                                 size_t max_days, size_t *out_day_count)
{
    float s_td = 0.0f, s_wk = 0.0f, s_mo = 0.0f, s_yr = 0.0f;
    size_t ring_cnt = 0;
    if (out_day_count) *out_day_count = 0;
    if (!s_mounted) goto done;

    time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    char td_str[12] = {0}, wk_str[12] = {0}, mo_str[8] = {0}, yr_str[6] = {0};
    if (tm_now.tm_year + 1900 >= 2024) {
        strftime(td_str, sizeof(td_str), "%Y-%m-%d", &tm_now);
        strftime(wk_str, sizeof(wk_str), "%G-W%V", &tm_now);
        strftime(mo_str, sizeof(mo_str), "%Y-%m", &tm_now);
        strftime(yr_str, sizeof(yr_str), "%Y", &tm_now);
    }

    energy_day_summary_t *ring = (out_days && max_days > 0)
        ? (energy_day_summary_t *)calloc(max_days, sizeof(energy_day_summary_t))
        : NULL;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool live_used = false;
    FILE *f = fopen(ENERGY_DAILY_CSV_PATH, "r");
    if (f) {
        char line[96];
        while (fgets(line, sizeof(line), f)) {
            char d[12] = {0};
            float sk = 0.0f, ek = 0.0f;
            unsigned long pw = 0;
            if (sscanf(line, "%11[^,],%f,%f,%lu", d, &sk, &ek, &pw) == 4 && strlen(d) == 10) {
                if (s_day_date[0] != '\0' && strcmp(d, s_day_date) == 0) {
                    sk = s_day_start_kwh;
                    ek = s_day_end_kwh;
                    pw = (unsigned long)s_day_peak_w;
                    live_used = true;
                }
                float kwh = (ek > sk) ? (ek - sk) : 0.0f;
                if (td_str[0] != '\0') {
                    if (strcmp(d, td_str) == 0) s_td += kwh;
                    if (strncmp(d, mo_str, 7) == 0) s_mo += kwh;
                    if (strncmp(d, yr_str, 4) == 0) s_yr += kwh;
                    struct tm tm_d = {0};
                    int y = 0, m = 0, day = 0;
                    if (sscanf(d, "%d-%d-%d", &y, &m, &day) == 3) {
                        tm_d.tm_year = y - 1900;
                        tm_d.tm_mon  = m - 1;
                        tm_d.tm_mday = day;
                        tm_d.tm_hour = 12;
                        mktime(&tm_d);
                        char dwk[12] = {0};
                        strftime(dwk, sizeof(dwk), "%G-W%V", &tm_d);
                        if (strcmp(dwk, wk_str) == 0) s_wk += kwh;
                    }
                }
                if (ring) {
                    size_t idx = ring_cnt % max_days;
                    strncpy(ring[idx].date, d, sizeof(ring[idx].date) - 1);
                    ring[idx].date[sizeof(ring[idx].date) - 1] = '\0';
                    ring[idx].kwh = kwh;
                    ring[idx].peak_w = (uint32_t)pw;
                    ring_cnt++;
                }
            }
        }
        fclose(f);
    }
    if (!live_used && s_day_date[0] != '\0') {
        float kwh = (s_day_end_kwh > s_day_start_kwh) ? (s_day_end_kwh - s_day_start_kwh) : 0.0f;
        if (td_str[0] != '\0') {
            if (strcmp(s_day_date, td_str) == 0) s_td += kwh;
            if (strncmp(s_day_date, mo_str, 7) == 0) s_mo += kwh;
            if (strncmp(s_day_date, yr_str, 4) == 0) s_yr += kwh;
            struct tm tm_d = {0};
            int y = 0, m = 0, day = 0;
            if (sscanf(s_day_date, "%d-%d-%d", &y, &m, &day) == 3) {
                tm_d.tm_year = y - 1900;
                tm_d.tm_mon  = m - 1;
                tm_d.tm_mday = day;
                tm_d.tm_hour = 12;
                mktime(&tm_d);
                char dwk[12] = {0};
                strftime(dwk, sizeof(dwk), "%G-W%V", &tm_d);
                if (strcmp(dwk, wk_str) == 0) s_wk += kwh;
            }
        }
        if (ring) {
            size_t idx = ring_cnt % max_days;
            strncpy(ring[idx].date, s_day_date, sizeof(ring[idx].date) - 1);
            ring[idx].date[sizeof(ring[idx].date) - 1] = '\0';
            ring[idx].kwh = kwh;
            ring[idx].peak_w = s_day_peak_w;
            ring_cnt++;
        }
    }
    xSemaphoreGive(s_lock);

    if (ring) {
        size_t n = ring_cnt < max_days ? ring_cnt : max_days;
        size_t start = ring_cnt > max_days ? (ring_cnt - max_days) : 0;
        for (size_t i = 0; i < n; i++) {
            out_days[i] = ring[(start + i) % max_days];
        }
        if (out_day_count) *out_day_count = n;
        free(ring);
    }

done:
    if (out_today) *out_today = s_td;
    if (out_week)  *out_week  = s_wk;
    if (out_month) *out_month = s_mo;
    if (out_year)  *out_year  = s_yr;
}
