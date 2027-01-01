#include "energy_meter.h"
#include "em_port.h"
#include "board.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define EM_BAUD          9600
#define EM_ADDRESS       1
#define EM_POLL_MS       2000
#define EM_ATTEMPTS      2        /* tries per poll before it counts as a failure */
#define EM_READY_TRIES   10       /* how often to ask "are you awake?" after power-up */
#define EM_READY_GAP_MS  300
#define EM_DIR_TRIES     5        /* give up on the direction register after this many misses */


#define EM_MIN_VOLTS     200.0f
#define EM_MIN_HZ        49.0f
#define EM_MAX_HZ        51.0f

static const char *TAG = "energy_meter";

static energy_meter_snapshot_t s_snap;     /* shared between tasks: guarded by s_lock */
static SemaphoreHandle_t       s_lock;
static int64_t                 s_last_ok_us;
static bool                    s_started;

static bool mains_looks_present(const jsy_measurements_t *m)
{
    float vmax = m->voltage_a;
    if (m->voltage_b > vmax) vmax = m->voltage_b;
    if (m->voltage_c > vmax) vmax = m->voltage_c;

    return vmax >= EM_MIN_VOLTS &&
           m->voltage_frequency >= EM_MIN_HZ &&
           m->voltage_frequency <= EM_MAX_HZ;
}

static void record_result(jsy_status_t st, const jsy_measurements_t *m, bool dir_ok, uint16_t dir)
{
    bool mains = (st == JSY_OK) && mains_looks_present(m);   /* computed outside the lock */

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.last_status = st;
    if (st == JSY_OK)
    {
        s_snap.data                 = *m;
        s_snap.has_data             = true;
        s_snap.direction_known      = dir_ok;
        s_snap.exporting            = dir_ok && (dir & 0x08);
        s_snap.phase_export_mask    = dir_ok ? (uint8_t)(dir & 0x07) : 0;
        s_snap.mains_present        = mains;
        s_snap.ok_count++;
        s_snap.consecutive_failures = 0;
        s_last_ok_us                = esp_timer_get_time();
    }
    else
    {
        /* keep s_snap.data untouched: readers still see the last good values */
        s_snap.fail_count++;
        s_snap.consecutive_failures++;
    }
    xSemaphoreGive(s_lock);
}

/* After power-up the module starts ANSWERING before its registers are valid
   (it can reply with zeros). It is only ready when the model register
   reads the expected ID. */
static bool wait_until_ready(jsy_device_t *dev)
{
    int64_t t0 = esp_timer_get_time();

    for (int i = 1; i <= EM_READY_TRIES; i++)
    {
        uint16_t model = 0;
        jsy_status_t st = jsy_read_registers(dev, JSY_REG_MODEL, 1, &model);

        if (st == JSY_OK && model == JSY_MODEL_ID)
        {
            ESP_LOGI(TAG, "meter ready on attempt %d, %lld ms after start",
                     i, (long long)((esp_timer_get_time() - t0) / 1000));
            return true;
        }

        if (st == JSY_OK)
        {
            ESP_LOGW(TAG, "meter answers but model reads 0x%04X (still starting?) (%d/%d)",
                     (unsigned)model, i, EM_READY_TRIES);
        }
        else
        {
            ESP_LOGW(TAG, "waiting for meter (%d/%d): %s", i, EM_READY_TRIES, jsy_status_str(st));
        }
        vTaskDelay(pdMS_TO_TICKS(EM_READY_GAP_MS));
    }
    return false;
}

/* The manual lists address/baud and range settings at 0x0000..0x0004.
   This variant may differ, so just log whatever it says. */
static void log_system_registers(jsy_device_t *dev)
{
    uint16_t r[5] = {0};
    jsy_status_t st = jsy_read_registers(dev, 0x0000, 5, r);
    if (st == JSY_OK)
    {
        ESP_LOGI(TAG, "system regs 0x0000..0x0004: %04X %04X %04X %04X %04X",
                 (unsigned)r[0], (unsigned)r[1], (unsigned)r[2], (unsigned)r[3], (unsigned)r[4]);
    }
    else
    {
        ESP_LOGW(TAG, "system register read failed: %s", jsy_status_str(st));
    }
}

static void energy_meter_task(void *arg)
{
    (void)arg;

    jsy_device_t dev = {
        .send          = em_port_send,
        .receive       = em_port_receive,
        .slave_address = EM_ADDRESS,
    };

    if (wait_until_ready(&dev))
    {
        log_system_registers(&dev);
    }
    else
    {
        ESP_LOGE(TAG, "meter did not answer after power-up; will keep trying");
    }

    int dir_misses = 0;
    while (1)
    {
        jsy_measurements_t m = {0};
        jsy_status_t st = JSY_ERR_TIMEOUT;

        for (int attempt = 1; attempt <= EM_ATTEMPTS; attempt++)
        {
            st = jsy_read_measurements(&dev, &m);
            if (st == JSY_OK) break;
            ESP_LOGW(TAG, "attempt %d/%d failed: %s", attempt, EM_ATTEMPTS, jsy_status_str(st));
        }

        /* Read separately so a meter variant without this register still measures normally */
        uint16_t dir = 0;
        bool dir_ok = false;
        if (st == JSY_OK && dir_misses < EM_DIR_TRIES)
        {
            dir_ok = (jsy_read_registers(&dev, JSY_REG_POWER_DIRECTION, 1, &dir) == JSY_OK);
            dir_misses = dir_ok ? 0 : dir_misses + 1;
            if (dir_misses == EM_DIR_TRIES)
                ESP_LOGW(TAG, "no power direction register; export cannot be detected");
        }

        record_result(st, &m, dir_ok, dir);
        vTaskDelay(pdMS_TO_TICKS(EM_POLL_MS));
    }
}

esp_err_t energy_meter_start(void)
{
    if (s_started) return ESP_ERR_INVALID_STATE;

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) return ESP_ERR_NO_MEM;

    esp_err_t err = board_rail_set(BOARD_RAIL_EM_3V3, true);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(100));            /* let the rail settle before driving the UART pins */

    err = em_port_init(EM_BAUD);
    if (err != ESP_OK) return err;

    if (xTaskCreate(energy_meter_task, "energy_meter", 4096, NULL, 5, NULL) != pdPASS)
        return ESP_ERR_NO_MEM;

    s_started = true;
    return ESP_OK;
}

bool energy_meter_get(energy_meter_snapshot_t *out)
{
    if (out == NULL || !s_started) return false;

    int64_t last_ok;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out    = s_snap;
    last_ok = s_last_ok_us;
    xSemaphoreGive(s_lock);

    /* A dead meter must not look alive: old data stays readable but is not valid */
    out->valid = false;
    if (out->has_data)
    {
        int64_t age = (esp_timer_get_time() - last_ok) / 1000;
        out->age_ms = age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
        out->valid  = age <= EM_STALE_MS;
    }
    return true;
}