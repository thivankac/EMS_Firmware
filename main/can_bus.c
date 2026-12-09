/**
 * @file can_bus.c
 * @brief CAN 2.0B (ESP-IDF v6.1 TWAI) driver, RX monitor, and periodic EMS telemetry.
 */
#include "can_bus.h"
#include "board.h"
#include "clavdaota.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "can_bus";

#define CAN_TX_SLOTS 8

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    bool     ext;
    bool     rtr;
    uint8_t  data[8];
} can_rx_item_t;

typedef struct {
    twai_frame_t  frame;
    uint8_t       data[8];
    volatile bool in_use;
} can_tx_slot_t;

static twai_node_handle_t s_node         = NULL;
static QueueHandle_t      s_rx_queue     = NULL;
static TaskHandle_t       s_rx_task      = NULL;
static bool               s_inited       = false;
static uint32_t           s_bitrate_kbps = 500;
static bool               s_tx_broadcast = true;
static bool               s_rx_monitor   = false;
static volatile bool      s_bus_off      = false;
static volatile uint32_t  s_tx_ok        = 0;
static volatile uint32_t  s_tx_fail      = 0;
static volatile uint32_t  s_rx_ok        = 0;
static volatile uint32_t  s_bus_err      = 0;

/* esp_twai queues pointers to twai_frame_t and its buffer asynchronously, so both
 * must stay alive in static DRAM until on_tx_done fires. */
static can_tx_slot_t      s_tx_slots[CAN_TX_SLOTS];

static bool IRAM_ATTR can_on_rx_done(twai_node_handle_t handle,
                                     const twai_rx_done_event_data_t *edata,
                                     void *user_ctx)
{
    (void)edata;
    (void)user_ctx;
    uint8_t buf[8] = {0};
    twai_frame_t frame = {
        .buffer = buf,
        .buffer_len = sizeof(buf),
    };
    BaseType_t woken = pdFALSE;
    if (twai_node_receive_from_isr(handle, &frame) == ESP_OK) {
        s_rx_ok++;
        if (s_rx_queue) {
            can_rx_item_t item = {
                .id  = frame.header.id,
                .dlc = (uint8_t)((frame.header.dlc <= 8) ? frame.header.dlc : 8),
                .ext = frame.header.ide != 0,
                .rtr = frame.header.rtr != 0,
            };
            memcpy(item.data, buf, item.dlc);
            xQueueSendFromISR(s_rx_queue, &item, &woken);
        }
    }
    return (woken == pdTRUE);
}

static bool IRAM_ATTR can_on_tx_done(twai_node_handle_t handle,
                                     const twai_tx_done_event_data_t *edata,
                                     void *user_ctx)
{
    (void)handle;
    (void)user_ctx;
    if (edata) {
        if (edata->is_tx_success) {
            s_tx_ok++;
        } else {
            s_tx_fail++;
        }
        for (int i = 0; i < CAN_TX_SLOTS; i++) {
            if (edata->done_tx_frame == &s_tx_slots[i].frame) {
                s_tx_slots[i].in_use = false;
                break;
            }
        }
    }
    return false;
}

static bool IRAM_ATTR can_on_state_change(twai_node_handle_t handle,
                                          const twai_state_change_event_data_t *edata,
                                          void *user_ctx)
{
    (void)handle;
    (void)user_ctx;
    if (edata) {
        s_bus_off = (edata->new_sta == TWAI_ERROR_BUS_OFF);
    }
    return false;
}

static bool IRAM_ATTR can_on_error(twai_node_handle_t handle,
                                   const twai_error_event_data_t *edata,
                                   void *user_ctx)
{
    (void)handle;
    (void)edata;
    (void)user_ctx;
    s_bus_err++;
    return false;
}

static bool valid_bitrate(uint32_t kbps)
{
    return (kbps == 125 || kbps == 250 || kbps == 500 || kbps == 1000);
}

static void reset_tx_slots(void)
{
    for (int i = 0; i < CAN_TX_SLOTS; i++) {
        s_tx_slots[i].in_use = false;
    }
}

static void can_rx_task(void *arg)
{
    (void)arg;
    can_rx_item_t item;
    for (;;) {
        if (s_inited && s_bus_off && s_node && board_rail_get(BOARD_RAIL_CAN485_5V)) {
            ESP_LOGW(TAG, "TWAI bus-off, initiating recovery");
            twai_node_recover(s_node);
            reset_tx_slots();
            s_bus_off = false;
        }
        if (xQueueReceive(s_rx_queue, &item, pdMS_TO_TICKS(200)) == pdTRUE) {
            if (s_rx_monitor) {
                char hex[32] = {0};
                int pos = 0;
                for (uint8_t i = 0; i < item.dlc && pos < (int)sizeof(hex) - 4; i++) {
                    pos += snprintf(hex + pos, sizeof(hex) - pos, "%02X ", item.data[i]);
                }
                clavda_serial_printf("[CAN RX] 0x%03lX [%u]%s: %s\n",
                                     (unsigned long)item.id,
                                     (unsigned)item.dlc,
                                     item.ext ? " EXT" : "",
                                     item.rtr ? "RTR" : hex);
            }
        }
    }
}

static esp_err_t can_start_node(uint32_t bitrate_kbps)
{
    if (!valid_bitrate(bitrate_kbps)) {
        return ESP_ERR_INVALID_ARG;
    }

    board_rail_set(BOARD_RAIL_CAN485_5V, true);
    reset_tx_slots();

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = PIN_CAN_TX,
            .rx = PIN_CAN_RX,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing = {
            .bitrate = bitrate_kbps * 1000U,
        },
        .fail_retry_cnt = 3,
        .tx_queue_depth = CAN_TX_SLOTS,
    };

    esp_err_t err = twai_new_node_onchip(&cfg, &s_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_new_node_onchip failed: %s", esp_err_to_name(err));
        return err;
    }

    twai_event_callbacks_t cbs = {
        .on_tx_done      = can_on_tx_done,
        .on_rx_done      = can_on_rx_done,
        .on_state_change = can_on_state_change,
        .on_error        = can_on_error,
    };
    err = twai_node_register_event_callbacks(s_node, &cbs, NULL);
    if (err != ESP_OK) {
        twai_node_delete(s_node);
        s_node = NULL;
        return err;
    }

    err = twai_node_enable(s_node);
    if (err != ESP_OK) {
        twai_node_delete(s_node);
        s_node = NULL;
        return err;
    }

    s_bitrate_kbps = bitrate_kbps;
    s_bus_off = false;
    s_inited = true;
    ESP_LOGI(TAG, "CAN (TWAI) started @ %lu kbps (TX=%d, RX=%d)",
             (unsigned long)bitrate_kbps, PIN_CAN_TX, PIN_CAN_RX);
    return ESP_OK;
}

esp_err_t can_bus_init(uint32_t bitrate_kbps)
{
    if (s_inited) return ESP_OK;
    if (!s_rx_queue) {
        s_rx_queue = xQueueCreate(16, sizeof(can_rx_item_t));
        if (!s_rx_queue) return ESP_ERR_NO_MEM;
    }
    esp_err_t err = can_start_node(bitrate_kbps);
    if (err != ESP_OK) return err;

    if (!s_rx_task) {
        xTaskCreate(can_rx_task, "can_rx", 4096, NULL, 4, &s_rx_task);
    }
    return ESP_OK;
}

esp_err_t can_bus_set_bitrate(uint32_t bitrate_kbps)
{
    if (!valid_bitrate(bitrate_kbps)) return ESP_ERR_INVALID_ARG;
    if (s_inited && s_node) {
        s_inited = false;
        twai_node_disable(s_node);
        twai_node_delete(s_node);
        s_node = NULL;
    }
    return can_start_node(bitrate_kbps);
}

esp_err_t can_bus_send(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    if (!s_inited || !s_node) return ESP_ERR_INVALID_STATE;
    if (!board_rail_get(BOARD_RAIL_CAN485_5V)) return ESP_ERR_INVALID_STATE;
    if (s_bus_off) return ESP_ERR_INVALID_STATE;
    if (dlc > 8) dlc = 8;

    can_tx_slot_t *slot = NULL;
    for (int i = 0; i < CAN_TX_SLOTS; i++) {
        if (!s_tx_slots[i].in_use) {
            slot = &s_tx_slots[i];
            break;
        }
    }
    if (!slot) {
        s_tx_fail++;
        return ESP_ERR_TIMEOUT;
    }

    slot->in_use = true;
    memset(slot->data, 0, sizeof(slot->data));
    if (data && dlc > 0) {
        memcpy(slot->data, data, dlc);
    }
    memset(&slot->frame, 0, sizeof(slot->frame));
    slot->frame.header.id  = (id > 0x7FFU) ? (id & TWAI_EXT_ID_MASK) : (id & TWAI_STD_ID_MASK);
    slot->frame.header.dlc = dlc;
    slot->frame.header.ide = (id > 0x7FFU) ? 1U : 0U;
    slot->frame.buffer     = slot->data;
    slot->frame.buffer_len = dlc;

    esp_err_t err = twai_node_transmit(s_node, &slot->frame, 20);
    if (err != ESP_OK) {
        slot->in_use = false;
        s_tx_fail++;
    }
    return err;
}

void can_bus_set_broadcast(bool en)
{
    s_tx_broadcast = en;
}

void can_bus_set_monitor(bool en)
{
    s_rx_monitor = en;
}

static inline void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static inline void put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

void can_bus_publish_ems(const energy_meter_snapshot_t *m, const battery_info_t *bat,
                         bool eco_mode, uint8_t phase_count, uint8_t relay_mask)
{
    if (!s_inited || !s_tx_broadcast || s_bus_off) return;
    if (!board_rail_get(BOARD_RAIL_CAN485_5V)) return;

    uint8_t d[8];

    if (m && m->valid) {
        /* 0x300: Va, Vb, Vc (0.1 V), Freq (0.01 Hz) */
        put_u16_le(d + 0, (uint16_t)(m->data.voltage_a * 10.0f));
        put_u16_le(d + 2, (uint16_t)(m->data.voltage_b * 10.0f));
        put_u16_le(d + 4, (uint16_t)(m->data.voltage_c * 10.0f));
        put_u16_le(d + 6, (uint16_t)(m->data.voltage_frequency * 100.0f));
        can_bus_send(0x300, d, 8);

        /* 0x301: Ia, Ib, Ic (0.01 A), PF (0.01) */
        put_u16_le(d + 0, (uint16_t)(m->data.current_a * 100.0f));
        put_u16_le(d + 2, (uint16_t)(m->data.current_b * 100.0f));
        put_u16_le(d + 4, (uint16_t)(m->data.current_c * 100.0f));
        put_u16_le(d + 6, (uint16_t)(m->data.power_factor_total * 100.0f));
        can_bus_send(0x301, d, 8);

        /* 0x302: Total Power (W), Total Energy (0.01 kWh) */
        put_u32_le(d + 0, m->data.total_active_power_w);
        put_u32_le(d + 4, (uint32_t)(m->data.total_energy_kwh * 100.0f));
        can_bus_send(0x302, d, 8);
    }

    /* 0x303: Battery mV, SoC%, State, MainsOK, Relays, EcoMode, PhaseCount */
    memset(d, 0, sizeof(d));
    if (bat) {
        put_u16_le(d + 0, (uint16_t)(bat->voltage * 1000.0f));
        d[2] = (uint8_t)bat->soc;
        d[3] = (uint8_t)bat->state;
    }
    d[4] = (m && m->valid && m->mains_present) ? 1 : 0;
    d[5] = relay_mask;
    d[6] = eco_mode ? 1 : 0;
    d[7] = phase_count;
    can_bus_send(0x303, d, 8);
}

void can_bus_publish_ocpp(bool profile_active, float limit_amps, float limit_watts,
                          uint8_t phases, int32_t tx_id)
{
    if (!s_inited || !s_tx_broadcast || s_bus_off) return;
    if (!board_rail_get(BOARD_RAIL_CAN485_5V)) return;

    uint8_t d[8] = {0};
    d[0] = (profile_active ? 0x01 : 0x00) | (tx_id > 0 ? 0x02 : 0x00);
    d[1] = phases;
    put_u16_le(d + 2, (uint16_t)(limit_amps > 0.0f ? limit_amps * 10.0f : 0.0f));
    put_u32_le(d + 4, (uint32_t)(limit_watts > 0.0f ? limit_watts : 0.0f));
    can_bus_send(0x304, d, 8);
}

void can_bus_get_stats(can_bus_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->initialized  = s_inited;
    out->bitrate_kbps = s_bitrate_kbps;
    out->tx_broadcast = s_tx_broadcast;
    out->rx_monitor   = s_rx_monitor;
    out->tx_ok        = s_tx_ok;
    out->tx_fail      = s_tx_fail;
    out->rx_ok        = s_rx_ok;
    out->bus_errors   = s_bus_err;
    snprintf(out->state_str, sizeof(out->state_str), "%s", "STOPPED");

    if (s_inited && s_node) {
        twai_node_status_t st = {0};
        twai_node_record_t rec = {0};
        if (twai_node_get_info(s_node, &st, &rec) == ESP_OK) {
            const char *s = "UNKNOWN";
            if      (st.state == TWAI_ERROR_ACTIVE)  s = "ACTIVE";
            else if (st.state == TWAI_ERROR_WARNING) s = "WARNING";
            else if (st.state == TWAI_ERROR_PASSIVE) s = "PASSIVE";
            else if (st.state == TWAI_ERROR_BUS_OFF) s = "BUS_OFF";
            snprintf(out->state_str, sizeof(out->state_str), "%s", s);
            out->bus_errors = rec.bus_err_num;
        }
    }
}
