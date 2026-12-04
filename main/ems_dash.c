#include "ems_dash.h"
#include "app_config.h"
#include "log_manager.h"
#include "meter_log.h"
#include "board.h"
#include "battery.h"
#include "energy_meter.h"
#include <ClavdaOTA.h>

extern bool ems_is_eco_mode(void);

/* Status & summary */
static clavda_widget_t *w_location;
static clavda_widget_t *w_power_mode;
static clavda_widget_t *w_last_event;
static clavda_widget_t *w_grid_status;
static clavda_widget_t *w_total_power;
static clavda_widget_t *w_power_history;
static clavda_widget_t *w_total_energy;
static clavda_widget_t *w_energy_today;
static clavda_widget_t *w_energy_week;
static clavda_widget_t *w_energy_month;
static clavda_widget_t *w_energy_year;
static clavda_widget_t *w_energy_chart;
static clavda_widget_t *w_frequency;
static clavda_widget_t *w_power_factor;

/* Static buffers kept alive for clavda_widget_set_series() */
static char        s_bar_lbl_buf[14][6];
static const char *s_bar_lbl_ptrs[14];
static float       s_bar_vals[14];

/* 3-phase voltages & currents */
static clavda_widget_t *w_va;
static clavda_widget_t *w_vb;
static clavda_widget_t *w_vc;
static clavda_widget_t *w_ia;
static clavda_widget_t *w_ib;
static clavda_widget_t *w_ic;

/* 18650 Battery */
static clavda_widget_t *w_bat_soc;
static clavda_widget_t *w_bat_voltage;
static clavda_widget_t *w_bat_state;

/* Controls */
static clavda_widget_t *w_relay_1;
static clavda_widget_t *w_relay_2;
static clavda_widget_t *w_beep_btn;

static void on_relay1_change(clavda_widget_t *widget, const clavda_input_t *in, void *user)
{
    (void)widget;
    (void)user;
    bool on = clavda_input_as_bool(in);
    board_relay_set(BOARD_RELAY_1, on);
    log_mgr_event(LOG_LVL_INFO, "DASH", "RLY1 -> %s", on ? "ON" : "OFF");
    clavda_serial_printf("Dashboard: RLY1 -> %s\n", on ? "ON" : "OFF");
}

static void on_relay2_change(clavda_widget_t *widget, const clavda_input_t *in, void *user)
{
    (void)widget;
    (void)user;
    bool on = clavda_input_as_bool(in);
    board_relay_set(BOARD_RELAY_2, on);
    log_mgr_event(LOG_LVL_INFO, "DASH", "RLY2 -> %s", on ? "ON" : "OFF");
    clavda_serial_printf("Dashboard: RLY2 -> %s\n", on ? "ON" : "OFF");
}

static void on_beep_change(clavda_widget_t *widget, const clavda_input_t *in, void *user)
{
    (void)user;
    if (clavda_input_as_bool(in)) {
        board_beep(100);
        log_mgr_event(LOG_LVL_INFO, "BUZZ", "Buzzer beep (Dashboard)");
        clavda_serial_printf("Dashboard: Beep!\n");
        clavda_widget_set_bool(widget, false);
    }
}

static ClavdaLevel bat_level(battery_state_t st)
{
    switch (st) {
    case BATTERY_CHARGING:      return CLAVDA_INFO;
    case BATTERY_FULL:          return CLAVDA_SUCCESS;
    case BATTERY_DISCHARGING:   return CLAVDA_WARNING;
    case BATTERY_NOT_CONNECTED: return CLAVDA_DANGER;
    default:                    return CLAVDA_NEUTRAL;
    }
}

void ems_dash_init(void)
{
    w_location      = clavda_widget_create("device_location");
    w_power_mode    = clavda_widget_create("power_mode");
    w_last_event    = clavda_widget_create("last_event");
    w_grid_status   = clavda_widget_create("grid_status");
    w_total_power   = clavda_widget_create("total_power");
    w_power_history = clavda_widget_create("power_history");
    w_total_energy  = clavda_widget_create("total_energy");
    w_energy_today  = clavda_widget_create("energy_today");
    w_energy_week   = clavda_widget_create("energy_week");
    w_energy_month  = clavda_widget_create("energy_month");
    w_energy_year   = clavda_widget_create("energy_year");
    w_energy_chart  = clavda_widget_create("energy_daily_chart");
    w_frequency     = clavda_widget_create("frequency");
    w_power_factor  = clavda_widget_create("power_factor");

    w_va = clavda_widget_create("voltage_a");
    w_vb = clavda_widget_create("voltage_b");
    w_vc = clavda_widget_create("voltage_c");
    w_ia = clavda_widget_create("current_a");
    w_ib = clavda_widget_create("current_b");
    w_ic = clavda_widget_create("current_c");

    w_bat_soc     = clavda_widget_create("bat_soc");
    w_bat_voltage = clavda_widget_create("bat_voltage");
    w_bat_state   = clavda_widget_create("bat_state");

    w_relay_1  = clavda_widget_create("relay_1");
    w_relay_2  = clavda_widget_create("relay_2");
    w_beep_btn = clavda_widget_create("beep_btn");

    clavda_widget_on_change(w_relay_1,  on_relay1_change, NULL);
    clavda_widget_on_change(w_relay_2,  on_relay2_change, NULL);
    clavda_widget_on_change(w_beep_btn, on_beep_change,   NULL);

    app_config_t cfg;
    app_config_get(&cfg);
    clavda_widget_set_status(w_location,    cfg.location, CLAVDA_INFO);
    clavda_widget_set_status(w_power_mode,  "Normal", CLAVDA_SUCCESS);
    clavda_widget_set_status(w_last_event,  "Booting...", CLAVDA_INFO);
    clavda_widget_set_status(w_grid_status, "Starting", CLAVDA_INFO);
    clavda_widget_set_bool(w_relay_1,  board_relay_get(BOARD_RELAY_1));
    clavda_widget_set_bool(w_relay_2,  board_relay_get(BOARD_RELAY_2));
    clavda_widget_set_bool(w_beep_btn, false);
}

void ems_dash_update(void)
{
    app_config_t cfg;
    app_config_get(&cfg);
    clavda_widget_set_status(w_location, cfg.location, CLAVDA_INFO);
    clavda_widget_set_status(w_power_mode,
                             ems_is_eco_mode() ? "Eco Mode" : "Normal",
                             ems_is_eco_mode() ? CLAVDA_WARNING : CLAVDA_SUCCESS);

    char ev_txt[96];
    log_lvl_t ev_lvl = LOG_LVL_INFO;
    if (log_mgr_get_last_event(ev_txt, sizeof(ev_txt), &ev_lvl)) {
        ClavdaLevel cl = (ev_lvl == LOG_LVL_ERR) ? CLAVDA_DANGER :
                         (ev_lvl == LOG_LVL_WARN) ? CLAVDA_WARNING : CLAVDA_INFO;
        clavda_widget_set_status(w_last_event, ev_txt, cl);
    }

    static uint8_t s_en_div = 0;
    if ((s_en_div++ % 15U) == 0U) {
        float e_td = 0, e_wk = 0, e_mo = 0, e_yr = 0;
        energy_day_summary_t days[14];
        size_t cnt = 0;
        meter_log_get_energy_totals(&e_td, &e_wk, &e_mo, &e_yr, days, 14, &cnt);
        clavda_widget_set_float(w_energy_today, e_td);
        clavda_widget_set_float(w_energy_week,  e_wk);
        clavda_widget_set_float(w_energy_month, e_mo);
        clavda_widget_set_float(w_energy_year,  e_yr);
        if (cnt > 0) {
            for (size_t i = 0; i < cnt; i++) {
                /* Label as MM-DD from YYYY-MM-DD */
                snprintf(s_bar_lbl_buf[i], sizeof(s_bar_lbl_buf[i]), "%.5s", days[i].date + 5);
                s_bar_lbl_ptrs[i] = s_bar_lbl_buf[i];
                s_bar_vals[i] = days[i].kwh;
            }
            clavda_widget_set_series(w_energy_chart, s_bar_lbl_ptrs, s_bar_vals, cnt);
        }
    }

    energy_meter_snapshot_t s;
    if (energy_meter_get(&s) && s.valid) {
        clavda_widget_set_status(w_grid_status,
                                 s.mains_present ? "Mains OK" : "Mains LOST",
                                 s.mains_present ? CLAVDA_SUCCESS : CLAVDA_DANGER);
        clavda_widget_set_int(w_total_power, (long)s.data.total_active_power_w);
        clavda_widget_add_point(w_power_history, (float)s.data.total_active_power_w);
        clavda_widget_set_float(w_total_energy, s.data.total_energy_kwh);
        clavda_widget_set_float(w_frequency,    s.data.voltage_frequency);
        clavda_widget_set_float(w_power_factor, s.data.power_factor_total);

        clavda_widget_set_float(w_va, s.data.voltage_a);
        clavda_widget_set_float(w_vb, s.data.voltage_b);
        clavda_widget_set_float(w_vc, s.data.voltage_c);
        clavda_widget_set_float(w_ia, s.data.current_a);
        clavda_widget_set_float(w_ib, s.data.current_b);
        clavda_widget_set_float(w_ic, s.data.current_c);
    } else {
        clavda_widget_set_status(w_grid_status, "Waiting Meter", CLAVDA_WARNING);
    }

    battery_info_t bat;
    if (battery_get_info(&bat) == ESP_OK) {
        clavda_widget_set_float(w_bat_soc,     bat.soc);
        clavda_widget_set_float(w_bat_voltage, bat.voltage);
        clavda_widget_set_status(w_bat_state,  battery_state_str(bat.state), bat_level(bat.state));
    }

    /* Keep relay toggles synced with CLI commands */
    clavda_widget_set_bool(w_relay_1, board_relay_get(BOARD_RELAY_1));
    clavda_widget_set_bool(w_relay_2, board_relay_get(BOARD_RELAY_2));
}
