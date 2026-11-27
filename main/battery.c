#include "battery.h"
#include "board.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "battery";

// Hardware: ESP32-S3 GPIO 4 is ADC1 Channel 3
#define BAT_ADC_UNIT     ADC_UNIT_1
#define BAT_ADC_CHANNEL  ADC_CHANNEL_3

// Voltage divider: R46 is in series with battery and R47 is to ground.
// 1M / 1M divider: V_ADC = V_BAT * R47 / (R46 + R47)
#define R46_TOP_OHM  (1000000.0f)
#define R47_BOTTOM_OHM (1000000.0f)
#define DIVIDER_RATIO ((R46_TOP_OHM + R47_BOTTOM_OHM) / R47_BOTTOM_OHM)

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t         s_cali_handle = NULL;
static bool                      s_cali_enabled = false;

static float calculate_soc(float v_bat)
{
    if (v_bat >= 4.18f) return 100.0f;
    if (v_bat <= 3.00f) return 0.0f;

    // Piecewise linear interpolation table for 18650 Li-ion cell
    static const struct { float v; float soc; } lut[] = {
        { 4.18f, 100.0f },
        { 4.10f,  90.0f },
        { 4.00f,  80.0f },
        { 3.90f,  70.0f },
        { 3.82f,  60.0f },
        { 3.76f,  50.0f },
        { 3.71f,  40.0f },
        { 3.66f,  30.0f },
        { 3.60f,  20.0f },
        { 3.50f,  10.0f },
        { 3.35f,   5.0f },
        { 3.00f,   0.0f },
    };

    int n = sizeof(lut) / sizeof(lut[0]);
    for (int i = 0; i < n - 1; i++)
    {
        if (v_bat <= lut[i].v && v_bat >= lut[i + 1].v)
        {
            float ratio = (v_bat - lut[i + 1].v) / (lut[i].v - lut[i + 1].v);
            return lut[i + 1].soc + ratio * (lut[i].soc - lut[i + 1].soc);
        }
    }
    return 0.0f;
}

esp_err_t battery_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = BAT_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t err = adc_oneshot_new_unit(&init_config, &s_adc_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "ADC unit init failed: %s", esp_err_to_name(err));
        return err;
    }

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    err = adc_oneshot_config_channel(s_adc_handle, BAT_ADC_CHANNEL, &config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "ADC channel config failed: %s", esp_err_to_name(err));
        return err;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = BAT_ADC_UNIT,
        .chan = BAT_ADC_CHANNEL,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_cali_create_scheme_curve_fitting(&cali_config, &s_cali_handle);
    if (err == ESP_OK)
    {
        s_cali_enabled = true;
        ESP_LOGI(TAG, "ADC curve fitting calibration enabled");
    }
    else
    {
        ESP_LOGW(TAG, "ADC calibration not available (%s), using nominal scale", esp_err_to_name(err));
    }
#endif

    ESP_LOGI(TAG, "Battery monitor initialized on GPIO 4 (ADC1_CH3)");
    return ESP_OK;
}

esp_err_t battery_get_info(battery_info_t *out)
{
    if (out == NULL || s_adc_handle == NULL) return ESP_ERR_INVALID_STATE;

    // Take average of 16 readings to filter noise
    int raw_acc = 0;
    for (int i = 0; i < 16; i++)
    {
        int raw = 0;
        esp_err_t err = adc_oneshot_read(s_adc_handle, BAT_ADC_CHANNEL, &raw);
        if (err != ESP_OK) return err;
        raw_acc += raw;
    }
    int raw_avg = raw_acc / 16;

    int voltage_mv = 0;
    if (s_cali_enabled)
    {
        adc_cali_raw_to_voltage(s_cali_handle, raw_avg, &voltage_mv);
    }
    else
    {
        voltage_mv = (raw_avg * 3300) / 4095;
    }

    // Convert to battery voltage through the 1M / 1M resistor divider.
    float v_adc = (float)voltage_mv / 1000.0f;
    float v_bat = v_adc * DIVIDER_RATIO;

    out->voltage = v_bat;
    out->soc = calculate_soc(v_bat);

    // Read active-low charger status pins
    out->chrg_active = (gpio_get_level(PIN_CHRG_N) == 0);
    out->stdby_active = (gpio_get_level(PIN_STDBY_N) == 0);

    if (v_bat < 2.50f)
    {
        out->state = BATTERY_NOT_CONNECTED;
    }
    else if (out->chrg_active)
    {
        out->state = BATTERY_CHARGING;
    }
    else if (out->stdby_active)
    {
        out->state = BATTERY_FULL;
    }
    else
    {
        out->state = BATTERY_DISCHARGING;
    }

    return ESP_OK;
}

const char *battery_state_str(battery_state_t state)
{
    switch (state)
    {
    case BATTERY_CHARGING:     return "CHARGING";
    case BATTERY_FULL:         return "FULL";
    case BATTERY_DISCHARGING:  return "ON BATTERY";
    default:                   return "NO BATTERY";
    }
}
