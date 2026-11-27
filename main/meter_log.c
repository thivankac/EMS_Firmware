#include "meter_log.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <ClavdaOTA.h>
#include <stdio.h>
#include <sys/stat.h>

#define LOG_FILE_PATH   "/spiffs/meter.csv"
#define LOG_MAX_BYTES   (5UL * 1024UL * 1024UL) /* Cap at 5 MB inside 7 MB SPIFFS */

static const char *TAG = "meter_log";

static const char *CSV_HEADER =
    "uptime_s,va,vb,vc,ia,ib,ic,p_w,e_kwh,hz,pf\n";

static SemaphoreHandle_t s_lock;
static bool     s_mounted = false;
static bool     s_enabled = true;
static uint32_t s_rows_written = 0;

static esp_err_t write_header_if_empty(void)
{
    struct stat st;
    if (stat(LOG_FILE_PATH, &st) == 0 && st.st_size > 0) {
        return ESP_OK;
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
        .max_files              = 4,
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

    struct stat st;
    if (stat(LOG_FILE_PATH, &st) == 0 && (size_t)st.st_size >= LOG_MAX_BYTES) {
        s_enabled = false;
        xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "CSV log reached %lu bytes cap, logging paused", (unsigned long)LOG_MAX_BYTES);
        return;
    }

    FILE *f = fopen(LOG_FILE_PATH, "a");
    if (f) {
        fprintf(f,
                "%lu,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%lu,%.2f,%.2f,%.2f\n",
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
        fclose(f);
        s_rows_written++;
    }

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

void meter_log_dump_csv(void)
{
    if (!s_mounted) {
        clavda_serial_printf("CSV storage not mounted\n");
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    FILE *f = fopen(LOG_FILE_PATH, "r");
    if (!f) {
        xSemaphoreGive(s_lock);
        clavda_serial_printf("No CSV file found\n");
        return;
    }

    clavda_serial_printf("--- BEGIN meter.csv ---\n");
    char line[256];
    int count = 0;
    while (fgets(line, sizeof(line), f) != NULL) {
        clavda_serial_printf("%s", line);
        if ((++count % 8) == 0) {
            clavda_loop();
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }
    fclose(f);
    clavda_serial_printf("--- END meter.csv ---\n");
    xSemaphoreGive(s_lock);
}

esp_err_t meter_log_clear(void)
{
    if (!s_mounted) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    remove(LOG_FILE_PATH);
    s_rows_written = 0;
    esp_err_t err = write_header_if_empty();
    xSemaphoreGive(s_lock);
    return err;
}
