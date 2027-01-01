/**
 * @file log_manager.c
 * @brief 30-day date-indexed EMS event logger, ESP-IDF warning/error hook,
 *        SNTP clock sync, and embedded HTTP Web UI on port 8080.
 */
#include "log_manager.h"
#include "app_config.h"
#include "battery.h"
#include "energy_meter.h"
#include "meter_log.h"

extern bool ems_is_eco_mode(void);
#include "wifi_app.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_sntp.h"
#include "esp_spiffs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <ClavdaOTA.h>
#include <ctype.h>
#include <dirent.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <time.h>

#define DAILY_PREFIX        "d_"
#define DAILY_SUFFIX        ".log"
#define UNSYNCED_LOG_PATH   "/spiffs/d_unsynced.log"
#define IDF_LOG_PATH        "/spiffs/idf_err.log"
#define IDF_BAK_PATH        "/spiffs/idf_err.log.1"
#define METER_CSV_PATH      "/spiffs/meter.csv"

#define DAILY_RETENTION_DAYS 30
#define DAILY_MAX_BYTES      (128UL * 1024UL) /* 128 KB max per day (~3.8 MB for 30 days) */
#define IDF_ROTATE_BYTES     (256UL * 1024UL)
#define LOG_WEB_PORT         8080
#define LOG_QUEUE_LEN        24

static const char *TAG = "log_mgr";

typedef struct {
    bool is_idf;
    char date[16]; /* "YYYY-MM-DD" or "unsynced" */
    char line[200];
} log_item_t;

static SemaphoreHandle_t s_lock = NULL;
static QueueHandle_t     s_queue = NULL;
static vprintf_like_t    s_orig_vprintf = NULL;
static bool              s_ready = false;
static httpd_handle_t    s_web = NULL;
static TaskHandle_t      s_writer_task = NULL;
static char              s_last_prune_date[16] = {0};
static char              s_last_evt_text[96] = "Booting...";
static log_lvl_t         s_last_evt_lvl = LOG_LVL_INFO;

static bool time_is_synced(void)
{
    time_t now = time(NULL);
    struct tm tm_info;
    localtime_r(&now, &tm_info);
    return (tm_info.tm_year + 1900) >= 2024;
}

static void get_today_and_stamp(char *date_buf, size_t date_sz, char *stamp_buf, size_t stamp_sz)
{
    if (time_is_synced()) {
        time_t now = time(NULL);
        struct tm tm_info;
        localtime_r(&now, &tm_info);
        strftime(date_buf, date_sz, "%Y-%m-%d", &tm_info);
        strftime(stamp_buf, stamp_sz, "%Y-%m-%d %H:%M:%S", &tm_info);
    } else {
        uint32_t s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        snprintf(date_buf, date_sz, "unsynced");
        if (s >= 60U) {
            snprintf(stamp_buf, stamp_sz, "Boot +%lum%02lus",
                     (unsigned long)(s / 60U), (unsigned long)(s % 60U));
        } else {
            snprintf(stamp_buf, stamp_sz, "Boot +%lus", (unsigned long)s);
        }
    }
}

static void build_daily_path(const char *date_str, char *out, size_t out_sz)
{
    snprintf(out, out_sz, "/spiffs/%s%s%s", DAILY_PREFIX, date_str, DAILY_SUFFIX);
}

static size_t get_file_size(const char *path)
{
    struct stat st;
    return (stat(path, &st) == 0) ? (size_t)st.st_size : 0;
}

static bool is_valid_date_str(const char *s)
{
    if (!s || strlen(s) != 10) return false;
    for (int i = 0; i < 10; i++) {
        if (i == 4 || i == 7) {
            if (s[i] != '-') return false;
        } else if (!isdigit((unsigned char)s[i])) {
            return false;
        }
    }
    return true;
}

/* Collect sorted (newest-first) list of YYYY-MM-DD dates present on SPIFFS */
static int list_daily_dates(char dates[][12], int max_dates)
{
    DIR *dir = opendir("/spiffs");
    if (!dir) return 0;

    int count = 0;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL && count < max_dates) {
        const char *name = ent->d_name;
        if (strncmp(name, DAILY_PREFIX, 2) == 0 && strlen(name) == 16 &&
            strcmp(name + 12, DAILY_SUFFIX) == 0) {
            char d[12];
            memcpy(d, name + 2, 10);
            d[10] = '\0';
            if (is_valid_date_str(d)) {
                strcpy(dates[count++], d);
            }
        }
    }
    closedir(dir);

    /* Sort descending (newest date first) */
    for (int i = 0; i < count - 1; i++) {
        for (int j = i + 1; j < count; j++) {
            if (strcmp(dates[j], dates[i]) > 0) {
                char tmp[12];
                strcpy(tmp, dates[i]);
                strcpy(dates[i], dates[j]);
                strcpy(dates[j], tmp);
            }
        }
    }
    return count;
}

/* Delete daily logs beyond DAILY_RETENTION_DAYS (keep newest 30 days) */
static void prune_old_daily_logs(void)
{
    char dates[48][12];
    int n = list_daily_dates(dates, 48);
    for (int i = DAILY_RETENTION_DAYS; i < n; i++) {
        char path[40];
        build_daily_path(dates[i], path, sizeof(path));
        remove(path);
    }
}

/* Merge pre-NTP boot events into today's dated file once clock is synced (caller holds s_lock) */
static void merge_unsynced_into_date(const char *today_date)
{
    if (!today_date || strcmp(today_date, "unsynced") == 0) return;
    if (get_file_size(UNSYNCED_LOG_PATH) == 0) return;

    char dst_path[40];
    build_daily_path(today_date, dst_path, sizeof(dst_path));

    FILE *src = fopen(UNSYNCED_LOG_PATH, "r");
    if (!src) return;
    FILE *dst = fopen(dst_path, "a");
    if (dst) {
        char buf[220];
        size_t cur = get_file_size(dst_path);
        while (fgets(buf, sizeof(buf), src)) {
            size_t len = strlen(buf);
            if (cur + len > DAILY_MAX_BYTES) break;
            fputs(buf, dst);
            cur += len;
        }
        fclose(dst);
        fclose(src);
        remove(UNSYNCED_LOG_PATH);
    } else {
        fclose(src);
    }
}

static void append_with_rotation(const char *path, const char *bak_path, const char *line, size_t max_bytes)
{
    if (get_file_size(path) >= max_bytes) {
        if (bak_path) {
            remove(bak_path);
            rename(path, bak_path);
        } else {
            return; /* cap daily file */
        }
    }
    FILE *f = fopen(path, "a");
    if (f) {
        fputs(line, f);
        fclose(f);
    }
}

static void log_writer_task(void *arg)
{
    (void)arg;
    log_item_t item;
    while (1) {
        if (xQueueReceive(s_queue, &item, portMAX_DELAY) == pdTRUE) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (item.is_idf) {
                append_with_rotation(IDF_LOG_PATH, IDF_BAK_PATH, item.line, IDF_ROTATE_BYTES);
            } else {
                if (strcmp(item.date, "unsynced") != 0) {
                    merge_unsynced_into_date(item.date);
                }
                char path[40];
                build_daily_path(item.date, path, sizeof(path));
                append_with_rotation(path, NULL, item.line, DAILY_MAX_BYTES);
                if (strcmp(item.date, "unsynced") != 0 &&
                    strcmp(item.date, s_last_prune_date) != 0) {
                    strncpy(s_last_prune_date, item.date, sizeof(s_last_prune_date) - 1);
                    prune_old_daily_logs();
                }
            }
            xSemaphoreGive(s_lock);
        }
    }
}

/* ---- ESP-IDF Runtime Log Hook (captures ESP_LOGE & ESP_LOGW) ----------- */

static int idf_log_vprintf_hook(const char *fmt, va_list args)
{
    va_list args_copy;
    va_copy(args_copy, args);

    int ret = s_orig_vprintf ? s_orig_vprintf(fmt, args) : vprintf(fmt, args);

    if (s_ready && s_queue && !xPortInIsrContext() &&
        xTaskGetCurrentTaskHandle() != s_writer_task) {
        char buf[200];
        int n = vsnprintf(buf, sizeof(buf) - 2, fmt, args_copy);
        if (n > 0) {
            const char *p = buf;
            if (p[0] == '\033') {
                const char *m = strchr(p, 'm');
                if (m) p = m + 1;
            }
            if ((p[0] == 'E' || p[0] == 'W') && p[1] == ' ' && p[2] == '(') {
                log_item_t item = { .is_idf = true };
                char date_tmp[16], stamp[28];
                get_today_and_stamp(date_tmp, sizeof(date_tmp), stamp, sizeof(stamp));
                snprintf(item.line, sizeof(item.line) - 1, "[%s] %.160s", stamp, p);
                item.line[sizeof(item.line) - 2] = '\0';
                size_t len = strlen(item.line);
                if (len > 0 && item.line[len - 1] != '\n') {
                    item.line[len] = '\n';
                    item.line[len + 1] = '\0';
                }
                xQueueSend(s_queue, &item, 0);
            }
        }
    }

    va_end(args_copy);
    return ret;
}

/* ---- Public Event & Query API ------------------------------------------ */

void log_mgr_event(log_lvl_t level, const char *src, const char *fmt, ...)
{
    if (!s_ready || !s_queue || !fmt) return;

    const char *lvl_str = "INFO";
    if (level == LOG_LVL_WARN) lvl_str = "WARN";
    else if (level == LOG_LVL_ERR) lvl_str = "ERR ";

    char msg[120];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    log_item_t item = { .is_idf = false };
    char stamp[28];
    get_today_and_stamp(item.date, sizeof(item.date), stamp, sizeof(stamp));
    snprintf(item.line, sizeof(item.line), "[%s] [%s] [%s] %s\n",
             stamp, lvl_str, src ? src : "SYS", msg);
    snprintf(s_last_evt_text, sizeof(s_last_evt_text), "[%s] %.80s",
             src ? src : "SYS", msg);
    s_last_evt_lvl = level;
    xQueueSend(s_queue, &item, 0);
}

bool log_mgr_get_last_event(char *out_text, size_t out_sz, log_lvl_t *out_lvl)
{
    if (!out_text || out_sz == 0) return false;
    snprintf(out_text, out_sz, "%s", s_last_evt_text);
    if (out_lvl) *out_lvl = s_last_evt_lvl;
    return true;
}

static void dump_filtered_file(const char *path, const char *title,
                               const char *filter, size_t max_lines)
{
    if (!s_ready) {
        clavda_serial_printf("Log manager not ready\n");
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    FILE *f = fopen(path, "r");
    if (!f) {
        xSemaphoreGive(s_lock);
        clavda_serial_printf("No %s entries recorded\n", title);
        return;
    }

    char line[220];
    size_t total = 0;
    while (fgets(line, sizeof(line), f)) {
        if (!filter || strstr(line, filter) != NULL) {
            total++;
        }
    }
    rewind(f);

    size_t skip = (max_lines > 0 && total > max_lines) ? (total - max_lines) : 0;
    size_t idx = 0, shown = 0;
    clavda_serial_printf("--- %s (%u matching) ---\n", title, (unsigned)total);
    while (fgets(line, sizeof(line), f)) {
        if (filter && strstr(line, filter) == NULL) continue;
        if (idx++ < skip) continue;
        clavda_serial_printf("%s", line);
        if ((++shown % 8) == 0) {
            clavda_loop();
            vTaskDelay(pdMS_TO_TICKS(25));
        }
    }
    fclose(f);
    xSemaphoreGive(s_lock);
}

void log_mgr_dump_events(const char *level_filter, size_t max_lines)
{
    char date[16], stamp[28], path[40];
    get_today_and_stamp(date, sizeof(date), stamp, sizeof(stamp));
    build_daily_path(date, path, sizeof(path));
    if (get_file_size(path) == 0 && strcmp(date, "unsynced") != 0) {
        /* Fallback to most recent stored date if today has none yet */
        char dates[48][12];
        if (list_daily_dates(dates, 48) > 0) {
            build_daily_path(dates[0], path, sizeof(path));
        }
    }
    dump_filtered_file(path, date, level_filter, max_lines);
}

void log_mgr_dump_date(const char *date_yyyy_mm_dd, size_t max_lines)
{
    if (!is_valid_date_str(date_yyyy_mm_dd)) {
        clavda_serial_printf("Invalid date format (use YYYY-MM-DD)\n");
        return;
    }
    char path[40];
    build_daily_path(date_yyyy_mm_dd, path, sizeof(path));
    dump_filtered_file(path, date_yyyy_mm_dd, NULL, max_lines);
}

void log_mgr_list_dates(void)
{
    if (!s_ready) return;
    char today[16], stamp[28];
    get_today_and_stamp(today, sizeof(today), stamp, sizeof(stamp));

    xSemaphoreTake(s_lock, portMAX_DELAY);
    merge_unsynced_into_date(today);
    char dates[48][12];
    int n = list_daily_dates(dates, 48);
    clavda_serial_printf("--- Stored Daily Logs (%d/%d days) ---\n", n, DAILY_RETENTION_DAYS);
    for (int i = 0; i < n; i++) {
        char path[40];
        build_daily_path(dates[i], path, sizeof(path));
        clavda_serial_printf("  %s  (%u B)\n", dates[i], (unsigned)get_file_size(path));
    }
    if (get_file_size(UNSYNCED_LOG_PATH) > 0) {
        clavda_serial_printf("  pre-ntp     (%u B)\n", (unsigned)get_file_size(UNSYNCED_LOG_PATH));
    }
    xSemaphoreGive(s_lock);
}

void log_mgr_dump_idf(size_t max_lines)
{
    dump_filtered_file(IDF_LOG_PATH, "IDF Warnings/Errors", NULL, max_lines);
}

void log_mgr_clear_events(void)
{
    if (!s_ready) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    char dates[48][12];
    int n = list_daily_dates(dates, 48);
    for (int i = 0; i < n; i++) {
        char path[40];
        build_daily_path(dates[i], path, sizeof(path));
        remove(path);
    }
    remove(UNSYNCED_LOG_PATH);
    xSemaphoreGive(s_lock);
}

void log_mgr_clear_idf(void)
{
    if (!s_ready) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    remove(IDF_LOG_PATH);
    remove(IDF_BAK_PATH);
    xSemaphoreGive(s_lock);
}

/* ---- HTTP Web UI (http://<ip>:8080) ------------------------------------ */

static esp_err_t stream_file_tail(httpd_req_t *req, const char *path, size_t tail_bytes)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    FILE *f = fopen(path, "r");
    if (!f) {
        xSemaphoreGive(s_lock);
        httpd_resp_sendstr_chunk(req, "(empty)\n");
        return ESP_OK;
    }
    size_t sz = get_file_size(path);
    if (tail_bytes > 0 && sz > tail_bytes) {
        fseek(f, (long)(sz - tail_bytes), SEEK_SET);
        char discard[220];
        fgets(discard, sizeof(discard), f);
    }
    char buf[220];
    while (fgets(buf, sizeof(buf), f)) {
        httpd_resp_sendstr_chunk(req, buf);
    }
    fclose(f);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

/* Stream up to max_lines matching date_prefix (e.g. "2026-12-01" or "[2026-12-01") across 1-2 files */
static esp_err_t stream_lines_for_date(httpd_req_t *req, const char *path1, const char *path2,
                                       const char *match_str, size_t max_lines)
{
    if (!match_str || !match_str[0]) return ESP_OK;
    char *ring = (char *)calloc(max_lines, 200);
    if (!ring) {
        httpd_resp_sendstr_chunk(req, "(out of memory)\n");
        return ESP_OK;
    }

    size_t count = 0;
    const char *paths[2] = { path1, path2 };
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int p = 0; p < 2; p++) {
        if (!paths[p]) continue;
        FILE *f = fopen(paths[p], "r");
        if (!f) continue;
        char buf[200];
        while (fgets(buf, sizeof(buf), f)) {
            if (strstr(buf, match_str) != NULL) {
                strncpy(ring + (count % max_lines) * 200, buf, 199);
                ring[(count % max_lines) * 200 + 199] = '\0';
                count++;
            }
        }
        fclose(f);
    }
    xSemaphoreGive(s_lock);

    if (count == 0) {
        httpd_resp_sendstr_chunk(req, "(empty)\n");
    } else {
        size_t n = count < max_lines ? count : max_lines;
        size_t start = count > max_lines ? (count - max_lines) : 0;
        for (size_t i = 0; i < n; i++) {
            httpd_resp_sendstr_chunk(req, ring + ((start + i) % max_lines) * 200);
        }
    }
    free(ring);
    return ESP_OK;
}

static esp_err_t send_download(httpd_req_t *req, const char *path, const char *filename)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    FILE *f = fopen(path, "rb");
    if (!f) {
        xSemaphoreGive(s_lock);
        httpd_resp_send_404(req);
        return ESP_OK;
    }

    char disp[64];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", filename);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);

    char buf[512];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
        httpd_resp_send_chunk(req, buf, (ssize_t)n);
    }
    fclose(f);
    xSemaphoreGive(s_lock);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static bool get_query_date(httpd_req_t *req, char *out_date, size_t out_sz)
{
    char query[48] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "date", out_date, out_sz) == ESP_OK) {
            return is_valid_date_str(out_date) || strcmp(out_date, "unsynced") == 0;
        }
    }
    return false;
}

static esp_err_t handle_web_root(httpd_req_t *req)
{
    size_t total_b = 0, used_b = 0;
    esp_spiffs_info("storage", &total_b, &used_b);

    char view_date[16] = {0};
    char today[16], stamp[28];
    get_today_and_stamp(today, sizeof(today), stamp, sizeof(stamp));

    xSemaphoreTake(s_lock, portMAX_DELAY);
    merge_unsynced_into_date(today);
    char dates[48][12];
    int n = list_daily_dates(dates, 48);
    xSemaphoreGive(s_lock);

    bool has_query = get_query_date(req, view_date, sizeof(view_date));
    if (!has_query) {
        if (strcmp(today, "unsynced") != 0) {
            strncpy(view_date, today, sizeof(view_date) - 1);
        } else if (n > 0) {
            strncpy(view_date, dates[0], sizeof(view_date) - 1);
        } else {
            strncpy(view_date, "unsynced", sizeof(view_date) - 1);
        }
    }

    unsigned used_kb = (unsigned)(used_b / 1024);
    unsigned total_kb = (unsigned)(total_b / 1024);
    unsigned pct = total_kb ? (used_kb * 100U) / total_kb : 0;
    size_t idf_sz = get_file_size(IDF_LOG_PATH);
    size_t csv_sz = get_file_size(METER_CSV_PATH);

    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_sendstr_chunk(req,
        "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>EMS Control &amp; Log Manager</title>"
        "<style>"
        "*{box-sizing:border-box}body{font-family:system-ui,-apple-system,sans-serif;max-width:1180px;margin:20px auto;padding:0 16px;"
        "background:radial-gradient(circle at top,#16223b 0%,#090e1a 60%);color:#e2e8f0;min-height:100vh}"
        ".hdr{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:12px;margin-bottom:18px;"
        "padding:14px 18px;background:rgba(30,41,59,.75);border:1px solid #334155;border-radius:14px;backdrop-filter:blur(8px)}"
        "h1{color:#fbbf24;margin:0;font-size:22px;letter-spacing:-.02em} h2{color:#fbbf24;margin:0 0 12px;font-size:15px;font-weight:700}"
        ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:12px;margin-bottom:14px}"
        ".stat{background:linear-gradient(180deg,#1e293b,#172033);padding:13px 15px;border-radius:12px;border:1px solid #334155;box-shadow:0 4px 14px rgba(0,0,0,.22)}"
        ".c-pwr{border-top:3px solid #f59e0b} .c-v{border-top:3px solid #3b82f6} .c-hz{border-top:3px solid #06b6d4} .c-bat{border-top:3px solid #10b981}"
        ".stat .lbl{font-size:11px;text-transform:uppercase;color:#94a3b8;letter-spacing:.06em;display:flex;align-items:center;gap:6px}"
        ".stat .val{font-size:18px;font-weight:700;margin-top:5px;color:#f8fafc} .sub{font-size:12px;color:#94a3b8;margin-top:3px}"
        ".dot{width:8px;height:8px;border-radius:50%;display:inline-block} .dok{background:#10b981;box-shadow:0 0 8px #10b981} .dno{background:#ef4444;box-shadow:0 0 8px #ef4444}"
        ".bar{height:6px;background:#0f172a;border-radius:4px;margin-top:8px;overflow:hidden}"
        ".bar>div{height:100%;background:linear-gradient(90deg,#3b82f6,#06b6d4)}"
        ".tabs{display:flex;gap:8px;margin-bottom:16px;background:#11192c;padding:6px;border-radius:12px;border:1px solid #263349;flex-wrap:wrap}"
        ".tab{padding:8px 15px;border-radius:8px;background:transparent;color:#94a3b8;cursor:pointer;border:none;font-weight:600;font-size:13px;transition:.15s}"
        ".tab:hover{color:#e2e8f0;background:#1e293b} .tab.act{background:linear-gradient(135deg,#2563eb,#1d4ed8);color:#fff;box-shadow:0 2px 10px rgba(37,99,235,.4)}"
        ".pane{display:none} .pane.act{display:block}"
        ".split{display:grid;grid-template-columns:340px 1fr;gap:16px}"
        "@media(max-width:860px){.split{grid-template-columns:1fr}}"
        ".card{background:rgba(30,41,59,.88);padding:16px;border-radius:12px;border:1px solid #334155;box-shadow:0 6px 20px rgba(0,0,0,.25)}"
        "pre{background:#020617;padding:12px;border-radius:8px;overflow:auto;max-height:460px;font-size:12px;line-height:1.5;color:#cbd5e1;margin:0;white-space:pre-wrap}"
        "table{width:100%;border-collapse:collapse;font-size:13px} th{position:sticky;top:0;background:#162032;color:#94a3b8;font-size:11px;text-transform:uppercase;letter-spacing:.04em}"
        "th,td{text-align:left;padding:8px;border-bottom:1px solid #263349} tbody tr:hover{background:rgba(51,65,85,.35)}"
        "tr.sel{background:rgba(37,99,235,.18)}"
        "a.btn,button.btn{display:inline-block;padding:6px 11px;border-radius:7px;text-decoration:none;font-weight:600;font-size:12px;background:#2563eb;color:#fff;border:none;cursor:pointer;transition:.15s}"
        "a.btn:hover,button.btn:hover{filter:brightness(1.12)} a.sec,button.sec{background:#334155;color:#e2e8f0} a.red{background:#dc2626} .fbtn.act,.pbtn.act{background:#f59e0b;color:#0f172a}"
        ".bdg{display:inline-block;padding:2px 8px;border-radius:99px;font-size:11px;font-weight:700}"
        ".bERR{background:#7f1d1d;color:#fecaca} .bWARN{background:#78350f;color:#fde68a} .bINFO{background:#064e3b;color:#a7f3d0}"
        ".inp{width:100%;margin-top:6px;padding:7px 9px;border-radius:7px;border:1px solid #334155;background:#0f172a;color:#e2e8f0}"
        ".rowh{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:12px}"
        "</style></head><body>");

    app_config_t ac;
    app_config_get(&ac);

    char meta[768];
    snprintf(meta, sizeof(meta),
        "<div class='hdr'><h1>EMS Log Manager <span style='font-size:14px;color:#94a3b8;font-weight:500'>(%s)</span></h1>"
        "<div style='display:flex;gap:8px;align-items:center'>"
        "<label style='font-size:12px;color:#94a3b8;cursor:pointer'><input id='ar' type='checkbox' onchange='toggleAr(this.checked)'> Auto-refresh (5s)</label>"
        "<a class='btn sec' href='/' onclick='refreshData();return false;'>Refresh</a></div></div>",
        ac.location);
    httpd_resp_sendstr_chunk(req, meta);

    snprintf(meta, sizeof(meta),
             "<div class='grid' id='topStats'>"
             "<div class='stat'><div class='lbl'>Device Clock</div><div class='val'>%s</div></div>"
             "<div class='stat'><div class='lbl'>SPIFFS Storage</div><div class='val'>%u / %u KB (%u%%)</div><div class='bar'><div style='width:%u%%'></div></div></div>"
             "<div class='stat'><div class='lbl'>Daily Logs</div><div class='val'>%d / %d Days</div></div>"
             "<div class='stat'><div class='lbl'>Diagnostics &amp; CSV</div><div class='val' style='font-size:14px'>IDF: %u B | CSV: %u B</div></div>"
             "</div>",
             strcmp(today, "unsynced") == 0 ? "Syncing NTP..." : stamp, used_kb, total_kb, pct, pct, n, DAILY_RETENTION_DAYS,
             (unsigned)idf_sz, (unsigned)csv_sz);
    httpd_resp_sendstr_chunk(req, meta);

    /* Live Readings Bar */
    energy_meter_snapshot_t ms;
    bool mok = (energy_meter_get(&ms) && ms.valid);
    battery_info_t bat;
    bool bok = (battery_get_info(&bat) == ESP_OK);
    char live[1024];
    const char *dot = (mok && ms.mains_present) ? "dok" : "dno";
    if (mok) {
        if (ac.phase_count == 1) {
            snprintf(live, sizeof(live),
                "<div class='grid' id='liveBar'>"
                "<div class='stat c-pwr'><div class='lbl'><span class='dot %s'></span>Live Power (%s)</div><div class='val'>%lu W</div><div class='sub'>Total: %.2f kWh</div></div>"
                "<div class='stat c-v'><div class='lbl'>Phase A (1-Phase)</div><div class='val'>%.1f V</div><div class='sub'>Current: %.2f A</div></div>"
                "<div class='stat c-hz'><div class='lbl'>Grid Quality</div><div class='val'>%.2f Hz</div><div class='sub'>Power Factor: %.2f</div></div>"
                "<div class='stat c-bat'><div class='lbl'>Battery &amp; Mode</div><div class='val'>%.0f%% (%.2fV)</div><div class='sub'>%s &nbsp;|&nbsp; %s Mode</div></div>"
                "</div>",
                dot, ms.mains_present ? "Mains OK" : "No Mains", (unsigned long)ms.data.total_active_power_w, ms.data.total_energy_kwh,
                ms.data.voltage_a, ms.data.current_a, ms.data.voltage_frequency, ms.data.power_factor_total,
                bok ? bat.soc : 0.0f, bok ? bat.voltage : 0.0f,
                bok ? battery_state_str(bat.state) : "-", ems_is_eco_mode() ? "Eco" : "Normal");
        } else {
            snprintf(live, sizeof(live),
                "<div class='grid' id='liveBar'>"
                "<div class='stat c-pwr'><div class='lbl'><span class='dot %s'></span>Live Power (%s)</div><div class='val'>%lu W</div><div class='sub'>Total: %.2f kWh</div></div>"
                "<div class='stat c-v'><div class='lbl'>Voltages &amp; Currents</div><div class='val' style='font-size:14px'>%.1f / %.1f / %.1f V</div><div class='sub'>%.2f / %.2f / %.2f A</div></div>"
                "<div class='stat c-hz'><div class='lbl'>Grid Quality</div><div class='val'>%.2f Hz</div><div class='sub'>Power Factor: %.2f</div></div>"
                "<div class='stat c-bat'><div class='lbl'>Battery &amp; Mode</div><div class='val'>%.0f%% (%.2fV)</div><div class='sub'>%s &nbsp;|&nbsp; %s Mode</div></div>"
                "</div>",
                dot, ms.mains_present ? "Mains OK" : "No Mains", (unsigned long)ms.data.total_active_power_w, ms.data.total_energy_kwh,
                ms.data.voltage_a, ms.data.voltage_b, ms.data.voltage_c,
                ms.data.current_a, ms.data.current_b, ms.data.current_c,
                ms.data.voltage_frequency, ms.data.power_factor_total,
                bok ? bat.soc : 0.0f, bok ? bat.voltage : 0.0f,
                bok ? battery_state_str(bat.state) : "-", ems_is_eco_mode() ? "Eco" : "Normal");
        }
    } else {
        snprintf(live, sizeof(live),
            "<div class='grid' id='liveBar'>"
            "<div class='stat c-pwr'><div class='lbl'><span class='dot dno'></span>Live Meter</div><div class='val' style='font-size:15px'>Waiting for meter...</div></div>"
            "<div class='stat c-bat'><div class='lbl'>Battery &amp; Mode</div><div class='val'>%.0f%% (%.2fV)</div><div class='sub'>%s Mode</div></div>"
            "</div>",
            bok ? bat.soc : 0.0f, bok ? bat.voltage : 0.0f, ems_is_eco_mode() ? "Eco" : "Normal");
    }
    httpd_resp_sendstr_chunk(req, live);

    httpd_resp_sendstr_chunk(req,
        "<div class='tabs'>"
        "<button class='tab act' onclick=\"st('ev',this)\">EMS Events &amp; Faults</button>"
        "<button class='tab' onclick=\"st('csv',this)\">Meter Readings (CSV)</button>"
        "<button class='tab' onclick=\"st('en',this)\">Energy &amp; Charts</button>"
        "<button class='tab' onclick=\"st('idf',this)\">Firmware Debug (IDF)</button>"
        "<button class='tab' onclick=\"st('cfg',this)\">Settings</button>"
        "</div>");

    /* Tab 1: Daily Events */
    httpd_resp_sendstr_chunk(req, "<div id='p-ev' class='pane act'><div class='split'><div class='card'>"
        "<div class='rowh'><h2>Dates</h2>"
        "<a class='btn red' href='#' onclick=\"return pinPost('/clear/events','Clear all daily logs?')\">Clear All</a></div>"
        "<div style='display:flex;flex-wrap:wrap;gap:6px;margin-bottom:10px'>"
        "<input id='dsch' type='text' placeholder='Search YYYY-MM-DD...' oninput='fd(this.value)' "
        "style='flex:1 1 130px;min-width:0;padding:6px 8px;border-radius:6px;border:1px solid #334155;background:#0f172a;color:#e2e8f0;font-size:12px'>"
        "<div style='display:flex;gap:6px;flex:0 0 auto'>"
        "<input id='dpk' type='date' style='min-width:0;padding:5px;border-radius:6px;border:1px solid #334155;background:#0f172a;color:#e2e8f0;font-size:12px'>"
        "<button class='btn' onclick=\"if(dpk.value)location='/?date='+dpk.value\">Go</button></div></div>"
        "<table id='dtbl'><tr><th>Date</th><th>Size</th><th>Actions</th></tr>");

    char row[512];
    for (int i = 0; i < n; i++) {
        char path[40];
        build_daily_path(dates[i], path, sizeof(path));
        const char *sel = (strcmp(dates[i], view_date) == 0) ? " class='sel'" : "";
        snprintf(row, sizeof(row),
                 "<tr%s><td><b>%s</b></td><td>%u B</td><td>"
                 "<a class='btn sec' href='/?date=%s'>View</a> "
                 "<a class='btn' href='/download/day?date=%s'>DL</a></td></tr>",
                 sel, dates[i], (unsigned)get_file_size(path), dates[i], dates[i]);
        httpd_resp_sendstr_chunk(req, row);
    }
    if (get_file_size(UNSYNCED_LOG_PATH) > 0) {
        const char *sel = (strcmp("unsynced", view_date) == 0) ? " class='sel'" : "";
        snprintf(row, sizeof(row),
                 "<tr%s><td>Pre-NTP Boot</td><td>%u B</td><td>"
                 "<a class='btn sec' href='/?date=unsynced'>View</a> "
                 "<a class='btn' href='/download/day?date=unsynced'>DL</a></td></tr>",
                 sel, (unsigned)get_file_size(UNSYNCED_LOG_PATH));
        httpd_resp_sendstr_chunk(req, row);
    }
    if (n == 0 && get_file_size(UNSYNCED_LOG_PATH) == 0) {
        httpd_resp_sendstr_chunk(req, "<tr><td colspan='3'>No daily logs recorded yet.</td></tr>");
    }
    httpd_resp_sendstr_chunk(req, "</table></div>");

    char view_path[40];
    build_daily_path(view_date, view_path, sizeof(view_path));
    snprintf(row, sizeof(row),
             "<div class='card'><div class='rowh'><h2>EMS Events: %s</h2><div>"
             "<button class='btn sec fbtn act' onclick=\"fl('',this)\">All</button> "
             "<button class='btn sec fbtn' onclick=\"fl('ERR',this)\">Errors</button> "
             "<button class='btn sec fbtn' onclick=\"fl('WARN',this)\">Warnings</button> "
             "<button class='btn sec fbtn' onclick=\"fl('INFO',this)\">Info</button> "
             "<a class='btn' href='/download/day?date=%s'>Download</a></div></div>",
             strcmp(view_date, "unsynced") == 0 ? "Pre-NTP Boot" : view_date, view_date);
    httpd_resp_sendstr_chunk(req, row);
    httpd_resp_sendstr_chunk(req,
        "<div style='overflow-x:auto;max-height:460px'><table id='evtbl'></table></div>"
        "<pre id='evpre' style='display:none'>");
    stream_file_tail(req, view_path, 16384);
    httpd_resp_sendstr_chunk(req, "</pre></div></div></div>");

    /* Tab 2: Firmware Debug (IDF) */
    snprintf(row, sizeof(row),
             "<div id='p-idf' class='pane'><div class='card'>"
             "<div class='rowh'><div><h2>Firmware Debug: %s</h2>",
             (has_query && is_valid_date_str(view_date)) ? view_date : "latest");
    httpd_resp_sendstr_chunk(req, row);
    httpd_resp_sendstr_chunk(req,
             "<div style='font-size:12px;color:#94a3b8'>Low-level driver, Modbus &amp; Wi-Fi messages for firmware troubleshooting.</div></div><div>"
             "<a class='btn' href='/download/idf'>Download idf_err.log</a> "
             "<a class='btn red' href='#' onclick=\"return pinPost('/clear/idf','Clear IDF debug log?')\">Clear</a>"
             "</div></div><div style='overflow-x:auto;max-height:460px'><table id='idftbl'></table></div>"
             "<pre id='idfraw' style='display:none'>");
    if (has_query && is_valid_date_str(view_date)) {
        char m[24];
        snprintf(m, sizeof(m), "[%s ", view_date);
        stream_lines_for_date(req, IDF_BAK_PATH, IDF_LOG_PATH, m, 80);
    } else {
        stream_file_tail(req, IDF_LOG_PATH, 16384);
    }
    httpd_resp_sendstr_chunk(req, "</pre></div></div>");

    /* Tab 3: Meter CSV */
    snprintf(row, sizeof(row),
             "<div id='p-csv' class='pane'><div class='card'>"
             "<div class='rowh'><h2>Energy Meter Readings: %s</h2><div>"
             "<a class='btn' href='/download/csv'>Download Full CSV</a> ",
             (has_query && is_valid_date_str(view_date)) ? view_date : "latest");
    httpd_resp_sendstr_chunk(req, row);
    if (has_query && is_valid_date_str(view_date)) {
        snprintf(row, sizeof(row),
                 "<a class='btn sec' href='/download/csv?date=%s'>Download %s CSV</a> ",
                 view_date, view_date);
        httpd_resp_sendstr_chunk(req, row);
    }
    httpd_resp_sendstr_chunk(req,
             "<a class='btn red' href='#' onclick=\"return pinPost('/clear/csv','Clear meter.csv?')\">Clear CSV</a>"
             "</div></div><div style='overflow-x:auto'><table id='csvtbl'></table></div>"
             "<pre id='csvraw' style='display:none'>");
    if (has_query && is_valid_date_str(view_date)) {
        char m[24];
        snprintf(m, sizeof(m), "%s ", view_date);
        stream_lines_for_date(req, "/spiffs/meter_prev.csv", METER_CSV_PATH, m, 40);
    } else {
        stream_file_tail(req, METER_CSV_PATH, 4096);
    }
    httpd_resp_sendstr_chunk(req, "</pre></div></div>");

    /* Tab 4: Energy & Charts */
    httpd_resp_sendstr_chunk(req,
        "<div id='p-en' class='pane'>"
        "<div class='grid' id='enStats'></div>"
        "<div class='card' style='margin-bottom:16px'><div class='rowh'><h2>Energy Consumption (kWh)</h2><div>"
        "<button class='btn sec pbtn act' onclick=\"renderEn('d',this)\">Daily</button> "
        "<button class='btn sec pbtn' onclick=\"renderEn('w',this)\">Weekly</button> "
        "<button class='btn sec pbtn' onclick=\"renderEn('m',this)\">Monthly</button> "
        "<button class='btn sec pbtn' onclick=\"renderEn('y',this)\">Annual</button> "
        "<a class='btn' href='/download/energy'>Download CSV</a></div></div>"
        "<canvas id='enCvs' style='width:100%;height:220px;background:#020617;border-radius:8px;margin-bottom:12px'></canvas>"
        "<div style='margin-bottom:8px'><input id='ensch' type='text' placeholder='Search date / week / month / year...' oninput='fen(this.value)' "
        "style='width:260px;max-width:100%;padding:6px 8px;border-radius:6px;border:1px solid #334155;background:#0f172a;color:#e2e8f0;font-size:12px'></div>"
        "<div style='overflow-x:auto;max-height:260px'><table id='entbl'></table></div></div>"
        "<div class='card'><h2>Live Power (W) &amp; Phase Voltages (V)</h2>"
        "<canvas id='lvCvs' style='width:100%;height:200px;background:#020617;border-radius:8px'></canvas>"
        "<pre id='enraw' style='display:none'>");
    stream_file_tail(req, ENERGY_DAILY_CSV_PATH, 16384);
    httpd_resp_sendstr_chunk(req, "</pre></div></div>");

    /* Tab 5: Settings */
    char *cfg_html = (char *)malloc(3584);
    if (cfg_html) {
        snprintf(cfg_html, 3584,
        "<div id='p-cfg' class='pane'><div class='card'>"
        "<div class='rowh'><h2>Thresholds &amp; System Settings</h2>"
        "<div><span id='cfgMsg' style='font-size:12px;color:#10b981;margin-right:8px'></span>"
        "<button class='btn' onclick='saveCfg()'>Save Settings</button> "
        "<a class='btn red' href='#' onclick=\"return pinPost('/reset/settings','Reset all settings to defaults?')\">Reset Defaults</a></div></div>"
        "<div class='grid'>"
        "<div class='stat'><div class='lbl'>Over-Voltage (V)</div><input id='c_ov' class='inp' type='number' step='0.5' value='%.1f'></div>"
        "<div class='stat'><div class='lbl'>Under-Voltage (V)</div><input id='c_uv' class='inp' type='number' step='0.5' value='%.1f'></div>"
        "<div class='stat'><div class='lbl'>Over-Current (A)</div><input id='c_oc' class='inp' type='number' step='0.5' value='%.1f'></div>"
        "<div class='stat'><div class='lbl'>Battery Low / Crit (%%)</div><div style='display:flex;gap:6px'><input id='c_bl' class='inp' type='number' value='%u'><input id='c_bc' class='inp' type='number' value='%u'></div></div>"
        "<div class='stat'><div class='lbl'>Eco Mode Delay (s)</div><input id='c_ed' class='inp' type='number' value='%u'></div>"
        "<div class='stat'><div class='lbl'>Deep Sleep Bat (%%) / Wake (s)</div><div style='display:flex;gap:6px'><input id='c_ss' class='inp' type='number' value='%u'><input id='c_sw' class='inp' type='number' value='%u'></div></div>"
        "<div class='stat'><div class='lbl'>CSV Interval (s)</div><input id='c_ci' class='inp' type='number' value='%u'></div>"
        "<div class='stat'><div class='lbl'>Timezone (POSIX TZ)</div><input id='c_tz' class='inp' type='text' value='%s'></div>"
        "<div class='stat'><div class='lbl'>Phase Mode</div><select id='c_ph' class='inp'><option value='3'%s>3-Phase</option><option value='1'%s>1-Phase</option></select></div>"
        "<div class='stat'><div class='lbl'>Tariff (Cost / kWh, 0=off)</div><input id='c_tf' class='inp' type='number' step='0.01' value='%.2f'></div>"
        "<div class='stat'><div class='lbl'>Device Location</div><input id='c_loc' class='inp' type='text' maxlength='31' value='%s'></div>"
        "<div class='stat'><div class='lbl'>Admin PIN (%s)</div><input id='c_pn' class='inp' type='password' placeholder='Set PIN or leave blank'></div>"
        "</div><label style='font-size:13px;color:#cbd5e1;cursor:pointer'><input id='c_bp' type='checkbox'%s> Buzzer beep on critical faults (Mains Lost / Over-V / Over-I / Crit Bat)</label>"
        "</div></div>",
        ac.over_volt_v, ac.under_volt_v, ac.over_curr_a,
        (unsigned)ac.bat_low_soc, (unsigned)ac.bat_crit_soc,
        (unsigned)ac.eco_delay_s, (unsigned)ac.sleep_soc, (unsigned)ac.sleep_wake_s,
        (unsigned)ac.csv_interval_s, ac.tz_str,
        ac.phase_count == 3 ? " selected" : "", ac.phase_count == 1 ? " selected" : "",
        ac.tariff_per_kwh, ac.location, ac.admin_pin[0] ? "Set" : "Off", ac.beep_on_fault ? " checked" : "");
        httpd_resp_sendstr_chunk(req, cfg_html);
        free(cfg_html);
    }
    snprintf(row, sizeof(row),
        "<script>const CFG_PH=%u,CFG_TF=%.4f,HAS_PIN=%s;",
        (unsigned)ac.phase_count, ac.tariff_per_kwh, ac.admin_pin[0] ? "true" : "false");
    httpd_resp_sendstr_chunk(req, row);
    httpd_resp_sendstr_chunk(req,
        "let evLines=[],csvRows=[],enDays=[],curEvLvl='',curEnMode='d',curTab='ev',arTimer=null;"
        "function getPin(){if(!HAS_PIN)return '';let p=sessionStorage.getItem('ems_pin')||'';if(!p){p=prompt('Enter Admin PIN:')||'';if(p)sessionStorage.setItem('ems_pin',p);}return p;}"
        "async function emsPost(u,body){const p=getPin();if(HAS_PIN&&!p)return null;"
        "const r=await fetch(u,{method:'POST',headers:{'X-EMS-PIN':encodeURIComponent(p)||'-','Content-Type':'application/x-www-form-urlencoded'},body:body||''});"
        "if(r.status===401)sessionStorage.removeItem('ems_pin');return r;}"
        "function pinPost(u,msg){if(!confirm(msg))return false;emsPost(u).then(r=>{if(!r)return;if(r.ok)location.reload();else alert(r.status===401?'Invalid PIN':'Request failed');});return false;}"
        "function esc(s){return s.replace(/&/g,'&amp;').replace(/</g,'&lt;');}"
        "function fmtTs(t){const m=t.match(/^(\\d{4}-\\d{2}-\\d{2})\\s+(\\d{2}):(\\d{2}):(\\d{2})$/);"
        "if(!m)return esc(t);let h=parseInt(m[2],10),ap=h>=12?'PM':'AM';h=h%12||12;"
        "return m[1]+' &nbsp;<b>'+String(h).padStart(2,'0')+':'+m[3]+':'+m[4]+' '+ap+'</b>';}"
        "function renderEv(lvl){curEvLvl=lvl;"
        "let h='<tr><th>Date &amp; Time</th><th>Level</th><th>Category</th><th>Event Details</th></tr>',cnt=0;"
        "evLines.forEach(l=>{const m=l.match(/^\\[([^\\]]+)\\]\\s*\\[([^\\]]+)\\]\\s*\\[([^\\]]+)\\]\\s*(.*)$/);"
        "if(!m){if(!lvl){h+='<tr><td colspan=4>'+esc(l)+'</td></tr>';cnt++;}return;}"
        "const lv=m[2].trim();if(lvl&&lv!==lvl)return;cnt++;"
        "h+='<tr><td style=\"white-space:nowrap\">'+fmtTs(m[1])+'</td><td><span class=\"bdg b'+lv+'\">'+lv+'</span></td>"
        "<td><b>'+esc(m[3].trim())+'</b></td><td>'+esc(m[4])+'</td></tr>';});"
        "if(!cnt)h+='<tr><td colspan=4>(no matching events)</td></tr>';"
        "document.getElementById('evtbl').innerHTML=h;}"
        "function renderIdf(){const lines=document.getElementById('idfraw').textContent.trim().split('\\n').filter(l=>l&&l!=='(empty)').reverse();"
        "let h='<tr><th>Date &amp; Time</th><th>Level</th><th>Module</th><th>Message</th></tr>';"
        "if(!lines.length)h+='<tr><td colspan=4>(no IDF warnings or errors)</td></tr>';"
        "else lines.forEach(l=>{const m=l.match(/^(?:\\[([^\\]]+)\\]\\s*)?([EW])\\s*\\(\\d+\\)\\s*([^:]+):\\s*(.*)$/);"
        "if(!m){h+='<tr><td colspan=4>'+esc(l)+'</td></tr>';return;}"
        "const lv=m[2]==='E'?'ERR':'WARN';"
        "h+='<tr><td style=\"white-space:nowrap\">'+(m[1]?fmtTs(m[1]):'-')+'</td><td><span class=\"bdg b'+lv+'\">'+lv+'</span></td>"
        "<td><b>'+esc(m[3].trim())+'</b></td><td>'+esc(m[4])+'</td></tr>';});"
        "document.getElementById('idftbl').innerHTML=h;}"
        "function renderCsv(){"
        "const idx=CFG_PH===1?[0,1,2,5,8,9,10,11]:[0,1,2,3,4,5,6,7,8,9,10,11];"
        "const allC=['Date &amp; Time','Uptime(s)','Va(V)','Vb(V)','Vc(V)','Ia(A)','Ib(A)','Ic(A)','Power(W)','Energy(kWh)','Freq(Hz)','PF'];"
        "const lines=csvRows.slice().reverse().slice(0,40);"
        "let h='<tr>'+idx.map(i=>'<th>'+allC[i]+'</th>').join('')+'</tr>';"
        "if(!lines.length)h+='<tr><td colspan='+idx.length+'>No meter readings yet.</td></tr>';"
        "else lines.forEach(p=>{h+='<tr><td style=\"white-space:nowrap\">'+fmtTs(p[0])+'</td>'+idx.slice(1).map(i=>'<td>'+p[i]+'</td>').join('')+'</tr>';});"
        "document.getElementById('csvtbl').innerHTML=h;}"
        "function isoWk(ds){const d=new Date(ds+'T00:00:00Z');d.setUTCDate(d.getUTCDate()+4-(d.getUTCDay()||7));const y=d.getUTCFullYear();const w=Math.ceil((((d-new Date(Date.UTC(y,0,1)))/864e5)+1)/7);return y+'-W'+String(w).padStart(2,'0');}"
        "function renderEnStats(){const now=new Date(),td=now.toISOString().slice(0,10),wk=isoWk(td),mo=td.slice(0,7),yr=td.slice(0,4);"
        "let sD=0,sW=0,sM=0,sY=0;enDays.forEach(r=>{if(r.d===td)sD+=r.k;if(isoWk(r.d)===wk)sW+=r.k;if(r.d.slice(0,7)===mo)sM+=r.k;if(r.d.slice(0,4)===yr)sY+=r.k;});"
        "document.getElementById('enStats').innerHTML="
        "[['Today',sD],['This Week',sW],['This Month',sM],['This Year',sY]].map(x=>\"<div class='stat'><div class='lbl'>\"+x[0]+\"</div><div class='val'>\"+x[1].toFixed(2)+' kWh'+(CFG_TF>0?' <span style=\"font-size:12px;color:#94a3b8\">('+(x[1]*CFG_TF).toFixed(2)+')</span>':'')+'</div></div>').join('');}"
        "function drawBars(items){const c=document.getElementById('enCvs'),W=c.clientWidth||700,H=220;c.width=W;c.height=H;const g=c.getContext('2d');g.clearRect(0,0,W,H);"
        "if(!items.length){g.fillStyle='#64748b';g.font='13px system-ui';g.fillText('No daily energy history yet (requires NTP sync + meter readings)',16,110);return;}"
        "const mx=Math.max(0.01,...items.map(x=>x.k)),pad=34,bw=Math.max(12,Math.min(48,(W-pad*2)/items.length-8));"
        "items.forEach((it,i)=>{const x=pad+i*((W-pad*2)/items.length)+4,bh=(it.k/mx)*(H-64),y=H-30-bh;"
        "g.fillStyle='#3b82f6';g.fillRect(x,y,bw,bh);"
        "g.fillStyle='#fbbf24';g.font='11px system-ui';g.fillText(it.k.toFixed(2),x,y-4);"
        "g.fillStyle='#94a3b8';g.fillText(it.lbl.slice(-5),x,H-12);});}"
        "function renderEn(mode,b){curEnMode=mode;if(b){document.querySelectorAll('.pbtn').forEach(x=>x.classList.remove('act'));b.classList.add('act');}"
        "const mp={};enDays.forEach(r=>{const k=mode==='d'?r.d:(mode==='w'?isoWk(r.d):(mode==='m'?r.d.slice(0,7):r.d.slice(0,4)));"
        "if(!mp[k])mp[k]={lbl:k,k:0,pw:0};mp[k].k+=r.k;if(r.pw>mp[k].pw)mp[k].pw=r.pw;});"
        "const arr=Object.values(mp).sort((a,b)=>a.lbl.localeCompare(b.lbl));"
        "drawBars(arr.slice(-14));let h='<tr><th>Period</th><th>Energy (kWh)</th>'+(CFG_TF>0?'<th>Est. Cost</th>':'')+'<th>Peak Power (W)</th></tr>';"
        "if(!arr.length)h+='<tr><td colspan='+(CFG_TF>0?4:3)+'>(no energy data yet)</td></tr>';"
        "else arr.slice().reverse().forEach(x=>{h+='<tr><td><b>'+x.lbl+'</b></td><td>'+x.k.toFixed(2)+' kWh</td>'+(CFG_TF>0?'<td>'+(x.k*CFG_TF).toFixed(2)+'</td>':'')+'<td>'+x.pw+' W</td></tr>';});"
        "document.getElementById('entbl').innerHTML=h;const q=document.getElementById('ensch');if(q&&q.value)fen(q.value);}"
        "let lvIdx=-1;"
        "function drawLive(){const c=document.getElementById('lvCvs'),W=c.clientWidth||700,H=210;c.width=W;c.height=H;const g=c.getContext('2d');g.clearRect(0,0,W,H);"
        "const pts=csvRows.slice(-40);if(pts.length<2){g.fillStyle='#64748b';g.font='13px system-ui';g.fillText('Waiting for at least 2 meter readings...',16,100);return;}"
        "const pw=pts.map(p=>parseFloat(p[8])||0),va=pts.map(p=>parseFloat(p[2])||0),vb=pts.map(p=>parseFloat(p[3])||0),vc=pts.map(p=>parseFloat(p[4])||0);"
        "const mxP=Math.max(100,...pw),mxV=Math.max(260,...va,...vb,...vc),pL=42,pR=42,pT=26,pB=24,gW=W-pL-pR,gH=H-pT-pB;"
        "g.strokeStyle='#1e293b';g.lineWidth=1;g.font='10px system-ui';"
        "[0,0.5,1].forEach(f=>{const y=pT+gH*(1-f);g.beginPath();g.moveTo(pL,y);g.lineTo(W-pR,y);g.stroke();"
        "g.fillStyle='#fbbf24';g.fillText(Math.round(mxP*f)+'W',4,y+3);"
        "g.fillStyle='#94a3b8';g.fillText(Math.round(mxV*f)+'V',W-pR+4,y+3);});"
        "function xy(i,v,mx){return[pL+i*gW/(pts.length-1),pT+gH*(1-v/mx)];}"
        "function line(arr,mx,col){g.beginPath();g.strokeStyle=col;g.lineWidth=2;arr.forEach((v,i)=>{const p=xy(i,v,mx);i?g.lineTo(p[0],p[1]):g.moveTo(p[0],p[1]);});g.stroke();}"
        "line(pw,mxP,'#fbbf24');line(va,mxV,'#3b82f6');if(CFG_PH===3){line(vb,mxV,'#10b981');line(vc,mxV,'#a855f7');}"
        "g.font='11px system-ui';const leg=[['Power(W)','#fbbf24',pL],['Va(V)','#3b82f6',pL+70]];if(CFG_PH===3){leg.push(['Vb(V)','#10b981',pL+125],['Vc(V)','#a855f7',pL+180]);}"
        "leg.forEach(l=>{g.fillStyle=l[1];g.fillText(l[0],l[2],16);});"
        "if(lvIdx>=0&&lvIdx<pts.length){const x=xy(lvIdx,0,1)[0];"
        "g.save();g.strokeStyle='#64748b';g.setLineDash([4,4]);g.beginPath();g.moveTo(x,pT);g.lineTo(x,H-pB);g.stroke();g.restore();"
        "const mk=[[pw[lvIdx],mxP,'#fbbf24'],[va[lvIdx],mxV,'#3b82f6']];if(CFG_PH===3)mk.push([vb[lvIdx],mxV,'#10b981'],[vc[lvIdx],mxV,'#a855f7']);"
        "mk.forEach(d=>{const pt=xy(lvIdx,d[0],d[1]);g.beginPath();g.arc(pt[0],pt[1],4,0,6.28);g.fillStyle=d[2];g.fill();g.strokeStyle='#020617';g.lineWidth=1.5;g.stroke();});"
        "const ts=pts[lvIdx][0].slice(-8),bx=x>W/2?x-168:x+10,by=pT+4,bh=CFG_PH===3?74:54;"
        "g.fillStyle='rgba(15,23,42,0.94)';g.strokeStyle='#475569';g.lineWidth=1;g.fillRect(bx,by,158,bh);g.strokeRect(bx,by,158,bh);"
        "g.font='11px system-ui';g.fillStyle='#e2e8f0';g.fillText(ts,bx+8,by+15);"
        "g.fillStyle='#fbbf24';g.fillText('Power: '+pw[lvIdx]+' W',bx+8,by+30);"
        "g.fillStyle='#3b82f6';g.fillText('Va: '+va[lvIdx].toFixed(1)+' V',bx+8,by+44);"
        "if(CFG_PH===3){g.fillStyle='#10b981';g.fillText('Vb: '+vb[lvIdx].toFixed(1)+' V',bx+82,by+44);"
        "g.fillStyle='#a855f7';g.fillText('Vc: '+vc[lvIdx].toFixed(1)+' V',bx+8,by+58);}}}"
        "(function(){const c=document.getElementById('lvCvs');if(!c)return;"
        "function pick(cx){const r=c.getBoundingClientRect(),n=Math.min(40,csvRows.length);if(n<2)return;"
        "const x=cx-r.left,pL=42,gW=r.width-84;lvIdx=Math.max(0,Math.min(n-1,Math.round((x-pL)*(n-1)/Math.max(1,gW))));drawLive();}"
        "c.addEventListener('mousemove',e=>pick(e.clientX));"
        "c.addEventListener('touchmove',e=>{if(e.touches[0])pick(e.touches[0].clientX);},{passive:true});"
        "c.addEventListener('mouseleave',()=>{lvIdx=-1;drawLive();});})();"
        "function applyData(){"
        "evLines=document.getElementById('evpre').textContent.trim().split('\\n').filter(l=>l&&l!=='(empty)').reverse();"
        "csvRows=document.getElementById('csvraw').textContent.trim().split('\\n').filter(l=>l&&!l.toLowerCase().startsWith('timestamp,')).map(l=>l.split(',')).filter(p=>p.length>=12);"
        "enDays=document.getElementById('enraw').textContent.trim().split('\\n').filter(l=>/^\\d{4}-\\d{2}-\\d{2},/.test(l)).map(l=>{const p=l.split(',');return{d:p[0],k:Math.max(0,parseFloat(p[2])-parseFloat(p[1])),pw:parseInt(p[3],10)||0};});"
        "renderEv(curEvLvl);renderIdf();renderCsv();renderEnStats();renderEn(curEnMode,null);if(curTab==='en')drawLive();}"
        "async function refreshData(){try{const r=await fetch(location.href,{cache:'no-store'});if(!r.ok)return;"
        "const doc=new DOMParser().parseFromString(await r.text(),'text/html');"
        "['topStats','liveBar','dtbl'].forEach(id=>{const a=document.getElementById(id),b=doc.getElementById(id);if(a&&b)a.innerHTML=b.innerHTML;});"
        "['evpre','idfraw','csvraw','enraw'].forEach(id=>{const a=document.getElementById(id),b=doc.getElementById(id);if(a&&b)a.textContent=b.textContent;});"
        "const ds=document.getElementById('dsch');if(ds&&ds.value)fd(ds.value);applyData();}catch(e){}}"
        "function st(id,b){curTab=id;document.querySelectorAll('.pane').forEach(p=>p.classList.remove('act'));"
        "document.querySelectorAll('.tab').forEach(t=>t.classList.remove('act'));"
        "document.getElementById('p-'+id).classList.add('act');b.classList.add('act');sessionStorage.setItem('ems_tab',id);"
        "if(id==='en'){renderEn(curEnMode,null);drawLive();}}"
        "function toggleAr(on){sessionStorage.setItem('ems_ar',on?'1':'0');if(arTimer){clearInterval(arTimer);arTimer=null;}if(on)arTimer=setInterval(refreshData,5000);}"
        "applyData();"
        "(function(){const t=sessionStorage.getItem('ems_tab'),tm={ev:0,csv:1,en:2,idf:3,cfg:4};"
        "if(t&&tm[t]!==undefined){st(t,document.querySelectorAll('.tab')[tm[t]]);}"
        "if(sessionStorage.getItem('ems_ar')==='1'){document.getElementById('ar').checked=true;toggleAr(true);}})();"
        "async function saveCfg(){"
        "const q=new URLSearchParams({ov:c_ov.value,uv:c_uv.value,oc:c_oc.value,bl:c_bl.value,bc:c_bc.value,"
        "ed:c_ed.value,ss:c_ss.value,sw:c_sw.value,ci:c_ci.value,tz:c_tz.value,ph:c_ph.value,tf:c_tf.value,loc:c_loc.value,bp:c_bp.checked?1:0});"
        "if(c_pn.value)q.set('pn',c_pn.value);"
        "const r=await emsPost('/save/settings',q.toString());if(!r)return;if(r.status===401){cfgMsg.textContent='Invalid PIN';return;}"
        "cfgMsg.textContent=r.ok?'Saved to NVS!':'Save failed';if(r.ok)setTimeout(()=>location.reload(),700);}"
        "function fl(k,b){document.querySelectorAll('.fbtn').forEach(x=>x.classList.remove('act'));b.classList.add('act');renderEv(k);}"
        "function fd(q){q=q.trim().toLowerCase();document.querySelectorAll('#dtbl tr').forEach((r,i)=>{"
        "if(i===0)return;r.style.display=r.cells[0].textContent.toLowerCase().includes(q)?'':'none';});}"
        "function fen(q){q=q.trim().toLowerCase();document.querySelectorAll('#entbl tr').forEach((r,i)=>{"
        "if(i===0)return;r.style.display=r.cells[0].textContent.toLowerCase().includes(q)?'':'none';});}"
        "</script></body></html>");

    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t handle_dl_day(httpd_req_t *req)
{
    char d[16] = {0};
    if (!get_query_date(req, d, sizeof(d))) {
        httpd_resp_send_404(req);
        return ESP_OK;
    }
    char path[40], fname[32];
    build_daily_path(d, path, sizeof(path));
    snprintf(fname, sizeof(fname), "EMS_%s.log", d);
    return send_download(req, path, fname);
}

static void url_decode_in_place(char *s);

/* Every state-changing request must carry X-EMS-PIN, even when no PIN is set (it is then
 * "-"): other websites cannot add that header, so they cannot trigger changes here. */
static bool check_pin(httpd_req_t *req)
{
    app_config_t c;
    app_config_get(&c);

    char pin[64] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-EMS-PIN", pin, sizeof(pin)) == ESP_OK) {
        url_decode_in_place(pin);
        if (strcmp(pin, c.admin_pin) == 0) return true;
        if (c.admin_pin[0] == '\0') return true;
        vTaskDelay(pdMS_TO_TICKS(500));   /* slow down guessing */
    }
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_sendstr(req, "Invalid or missing PIN");
    return false;
}

static esp_err_t handle_dl_idf(httpd_req_t *req)    { return send_download(req, IDF_LOG_PATH, "idf_err.log"); }
static esp_err_t handle_dl_energy(httpd_req_t *req) { meter_log_flush(); return send_download(req, ENERGY_DAILY_CSV_PATH, "EMS_energy_daily.csv"); }

static esp_err_t handle_dl_csv(httpd_req_t *req)
{
    meter_log_flush();
    char d[16] = {0};
    if (!get_query_date(req, d, sizeof(d)) || !is_valid_date_str(d)) {
        return send_download(req, METER_CSV_PATH, "meter.csv");
    }

    char disp[64], m[24];
    snprintf(disp, sizeof(disp), "attachment; filename=\"EMS_meter_%s.csv\"", d);
    snprintf(m, sizeof(m), "%s ", d);
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);
    httpd_resp_sendstr_chunk(req, "Timestamp,Uptime_s,Va_V,Vb_V,Vc_V,Ia_A,Ib_A,Ic_A,Power_W,Energy_kWh,Freq_Hz,PF\n");

    const char *paths[2] = { "/spiffs/meter_prev.csv", METER_CSV_PATH };
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int p = 0; p < 2; p++) {
        FILE *f = fopen(paths[p], "r");
        if (!f) continue;
        char buf[160];
        while (fgets(buf, sizeof(buf), f)) {
            if (strncmp(buf, m, strlen(m)) == 0) {
                httpd_resp_sendstr_chunk(req, buf);
            }
        }
        fclose(f);
    }
    xSemaphoreGive(s_lock);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t handle_clr_events(httpd_req_t *req) { if (!check_pin(req)) return ESP_OK; log_mgr_clear_events(); return httpd_resp_sendstr(req, "OK"); }
static esp_err_t handle_clr_idf(httpd_req_t *req)    { if (!check_pin(req)) return ESP_OK; log_mgr_clear_idf();    return httpd_resp_sendstr(req, "OK"); }
static esp_err_t handle_clr_csv(httpd_req_t *req)    { if (!check_pin(req)) return ESP_OK; meter_log_clear(); log_mgr_event(LOG_LVL_INFO, "CFG", "Meter CSV cleared"); return httpd_resp_sendstr(req, "OK"); }

static void url_decode_in_place(char *s)
{
    char *dst = s;
    while (*s) {
        if (*s == '+') {
            *dst++ = ' ';
            s++;
        } else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            char hex[3] = { s[1], s[2], '\0' };
            *dst++ = (char)strtol(hex, NULL, 16);
            s += 3;
        } else {
            *dst++ = *s++;
        }
    }
    *dst = '\0';
}

static esp_err_t handle_save_settings(httpd_req_t *req)
{
    if (!check_pin(req)) return ESP_OK;
    char q[640] = {0}, v[100] = {0};
    size_t got = 0;
    if (req->content_len == 0 || req->content_len >= sizeof(q)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad form size");
        return ESP_FAIL;
    }
    while (got < req->content_len) {
        int r = httpd_req_recv(req, q + got, req->content_len - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            httpd_resp_send_err(req, HTTPD_408_REQ_TIMEOUT, NULL);
            return ESP_FAIL;
        }
        if (r <= 0) return ESP_FAIL;
        got += (size_t)r;
    }
    app_config_t c;
    app_config_get(&c);
    if (httpd_query_key_value(q, "ov", v, sizeof(v)) == ESP_OK) c.over_volt_v    = strtof(v, NULL);
    if (httpd_query_key_value(q, "uv", v, sizeof(v)) == ESP_OK) c.under_volt_v   = strtof(v, NULL);
    if (httpd_query_key_value(q, "oc", v, sizeof(v)) == ESP_OK) c.over_curr_a    = strtof(v, NULL);
    if (httpd_query_key_value(q, "bl", v, sizeof(v)) == ESP_OK) c.bat_low_soc    = (uint8_t)atoi(v);
    if (httpd_query_key_value(q, "bc", v, sizeof(v)) == ESP_OK) c.bat_crit_soc   = (uint8_t)atoi(v);
    if (httpd_query_key_value(q, "ed", v, sizeof(v)) == ESP_OK) c.eco_delay_s    = (uint16_t)atoi(v);
    if (httpd_query_key_value(q, "ss", v, sizeof(v)) == ESP_OK) c.sleep_soc      = (uint8_t)atoi(v);
    if (httpd_query_key_value(q, "sw", v, sizeof(v)) == ESP_OK) c.sleep_wake_s   = (uint16_t)atoi(v);
    if (httpd_query_key_value(q, "ci", v, sizeof(v)) == ESP_OK) c.csv_interval_s = (uint16_t)atoi(v);
    if (httpd_query_key_value(q, "bp", v, sizeof(v)) == ESP_OK) c.beep_on_fault  = (atoi(v) != 0);
    if (httpd_query_key_value(q, "ph", v, sizeof(v)) == ESP_OK) c.phase_count    = (uint8_t)atoi(v);
    if (httpd_query_key_value(q, "tf", v, sizeof(v)) == ESP_OK) c.tariff_per_kwh = strtof(v, NULL);
    if (httpd_query_key_value(q, "pn", v, sizeof(v)) == ESP_OK) {
        url_decode_in_place(v);
        strncpy(c.admin_pin, v, sizeof(c.admin_pin) - 1);
        c.admin_pin[sizeof(c.admin_pin) - 1] = '\0';
    }
    if (httpd_query_key_value(q, "loc", v, sizeof(v)) == ESP_OK && v[0] != '\0') {
        url_decode_in_place(v);
        strncpy(c.location, v, sizeof(c.location) - 1);
        c.location[sizeof(c.location) - 1] = '\0';
    }
    if (httpd_query_key_value(q, "tz", v, sizeof(v)) == ESP_OK && v[0] != '\0') {
        url_decode_in_place(v);
        strncpy(c.tz_str, v, sizeof(c.tz_str) - 1);
        c.tz_str[sizeof(c.tz_str) - 1] = '\0';
        setenv("TZ", c.tz_str, 1);
        tzset();
    }
    app_config_set(&c);
    log_mgr_event(LOG_LVL_INFO, "CFG", "Settings updated (OV=%.1fV UV=%.1fV OC=%.1fA Sleep=%u%%)",
                  c.over_volt_v, c.under_volt_v, c.over_curr_a, (unsigned)c.sleep_soc);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static esp_err_t handle_reset_settings(httpd_req_t *req)
{
    if (!check_pin(req)) return ESP_OK;
    app_config_reset();
    app_config_t c;
    app_config_get(&c);
    setenv("TZ", c.tz_str, 1);
    tzset();
    log_mgr_event(LOG_LVL_INFO, "CFG", "Settings reset to defaults");
    return httpd_resp_sendstr(req, "OK");
}

static void on_sntp_time_sync(struct timeval *tv)
{
    (void)tv;
    time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    char ts[32];
    strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_now);
    ESP_LOGI(TAG, "SNTP time synced: %s", ts);
    log_mgr_event(LOG_LVL_INFO, "TIME", "NTP time synced: %s", ts);
}

bool log_manager_is_time_synced(void)
{
    time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    return (tm_now.tm_year + 1900 >= 2024);
}

void log_manager_sync_time_now(void)
{
    app_config_t ac;
    app_config_get(&ac);
    setenv("TZ", ac.tz_str, 1);
    tzset();

    if (!esp_sntp_enabled()) {
        esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
        esp_sntp_setservername(0, "pool.ntp.org");
        esp_sntp_set_time_sync_notification_cb(on_sntp_time_sync);
        esp_sntp_init();
    } else {
        esp_sntp_restart();
    }
}

esp_err_t log_manager_set_time_manual(const char *datetime_str)
{
    if (!datetime_str) return ESP_ERR_INVALID_ARG;
    struct tm tm_in = {0};
    if (sscanf(datetime_str, "%d-%d-%d %d:%d:%d",
               &tm_in.tm_year, &tm_in.tm_mon, &tm_in.tm_mday,
               &tm_in.tm_hour, &tm_in.tm_min, &tm_in.tm_sec) != 6) {
        return ESP_ERR_INVALID_ARG;
    }
    if (tm_in.tm_year < 2024 || tm_in.tm_mon < 1 || tm_in.tm_mon > 12 ||
        tm_in.tm_mday < 1 || tm_in.tm_mday > 31 ||
        tm_in.tm_hour < 0 || tm_in.tm_hour > 23 ||
        tm_in.tm_min < 0 || tm_in.tm_min > 59 ||
        tm_in.tm_sec < 0 || tm_in.tm_sec > 59) {
        return ESP_ERR_INVALID_ARG;
    }

    app_config_t ac;
    app_config_get(&ac);
    setenv("TZ", ac.tz_str, 1);
    tzset();

    tm_in.tm_year -= 1900;
    tm_in.tm_mon  -= 1;
    tm_in.tm_isdst = -1;
    time_t epoch = mktime(&tm_in);
    if (epoch <= 0) return ESP_FAIL;

    struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    log_mgr_event(LOG_LVL_INFO, "TIME", "Manual time set: %s", datetime_str);
    return ESP_OK;
}

void log_manager_start_web(void)
{
    log_manager_sync_time_now();

    if (!s_ready || s_web != NULL) return;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size       = 8192;
    cfg.server_port      = LOG_WEB_PORT;
    cfg.ctrl_port        = 32770;
    cfg.max_open_sockets = 4;
    cfg.max_uri_handlers = 12;
    cfg.lru_purge_enable = true;

    if (httpd_start(&s_web, &cfg) == ESP_OK) {
        const httpd_uri_t uris[] = {
            { .uri = "/",               .method = HTTP_GET, .handler = handle_web_root },
            { .uri = "/download/day",   .method = HTTP_GET, .handler = handle_dl_day },
            { .uri = "/download/idf",   .method = HTTP_GET, .handler = handle_dl_idf },
            { .uri = "/download/csv",   .method = HTTP_GET, .handler = handle_dl_csv },
            { .uri = "/download/energy",.method = HTTP_GET, .handler = handle_dl_energy },
            { .uri = "/clear/events",   .method = HTTP_POST, .handler = handle_clr_events },
            { .uri = "/clear/idf",      .method = HTTP_POST, .handler = handle_clr_idf },
            { .uri = "/clear/csv",      .method = HTTP_POST, .handler = handle_clr_csv },
            { .uri = "/save/settings",  .method = HTTP_POST, .handler = handle_save_settings },
            { .uri = "/reset/settings", .method = HTTP_POST, .handler = handle_reset_settings },
        };
        for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
            httpd_register_uri_handler(s_web, &uris[i]);
        }
        ESP_LOGI(TAG, "Log Manager Web UI running on port %d", LOG_WEB_PORT);
    }
}

esp_err_t log_manager_init(void)
{
    if (s_ready) return ESP_OK;

    if (!esp_spiffs_mounted("storage")) {
        esp_vfs_spiffs_conf_t conf = {
            .base_path              = "/spiffs",
            .partition_label        = "storage",
            .max_files              = 6,
            .format_if_mount_failed = true,
        };
        esp_err_t err = esp_vfs_spiffs_register(&conf);
        if (err != ESP_OK) return err;
    }

    s_lock = xSemaphoreCreateMutex();
    s_queue = xQueueCreate(LOG_QUEUE_LEN, sizeof(log_item_t));
    if (!s_lock || !s_queue) return ESP_ERR_NO_MEM;

    if (xTaskCreate(log_writer_task, "log_writer", 6144, NULL, 2, &s_writer_task) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    s_orig_vprintf = esp_log_set_vprintf(idf_log_vprintf_hook);
    s_ready = true;
    return ESP_OK;
}
