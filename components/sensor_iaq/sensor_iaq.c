// sensor_iaq.c
#include <math.h>
#include <string.h>
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "bsec_interface.h"
#include "bsec_datatypes.h"
#include "bsec_port.h"

static const char *TAG = "SENSOR_IAQ";

/* ---------- Accuracy helper ---------- */
static const char* acc_text(int8_t acc)
{
    switch (acc) {
        case 3: return "high";
        case 2: return "medium";
        case 1: return "low";
        default: return "unreliable";
    }
}

/* ---------- BSEC state in NVS ---------- */
#define NVS_NAMESPACE   "bsec"
#define NVS_KEY_STATE   "state"

static esp_err_t nvs_init_once(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

static bool bsec_state_load(uint8_t *buf, uint32_t *len)
{
    if (!buf || !len) return false;

    *len = 0;
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) return false;

    size_t sz = 0;
    err = nvs_get_blob(h, NVS_KEY_STATE, NULL, &sz);
    if (err == ESP_OK && sz > 0 && sz <= BSEC_MAX_STATE_BLOB_SIZE) {
        if (nvs_get_blob(h, NVS_KEY_STATE, buf, &sz) == ESP_OK) {
            *len = (uint32_t)sz;
            nvs_close(h);
            return true;
        }
    }
    nvs_close(h);
    return false;
}

static void bsec_state_save(const uint8_t *buf, uint32_t len)
{
    if (!buf || len == 0 || len > BSEC_MAX_STATE_BLOB_SIZE) return;

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, NVS_KEY_STATE, buf, len) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

/* ---------- Public entrypoint ---------- */
void sensor_iaq_start(void)
{
    ESP_LOGI(TAG, "Starting BSEC (IAQ + Pressure)…");

    /* NVS (for BSEC state) */
    ESP_ERROR_CHECK(nvs_init_once());

    /* Init sensor + BSEC via your port */
#ifndef CONFIG_BME68X_SDA
#  define CONFIG_BME68X_SDA 21
#endif
#ifndef CONFIG_BME68X_SCL
#  define CONFIG_BME68X_SCL 22
#endif
#ifndef CONFIG_BME68X_ADDR
#  define CONFIG_BME68X_ADDR 0x76
#endif

    if (bsec_port_init_i2c(CONFIG_BME68X_SDA, CONFIG_BME68X_SCL, CONFIG_BME68X_ADDR) != 0) {
        ESP_LOGE(TAG, "bsec_port_init_i2c failed");
        vTaskDelete(NULL);
        return;
    }

    /* Restore BSEC state (if any) */
    {
        uint8_t state[BSEC_MAX_STATE_BLOB_SIZE] = {0};
        uint32_t state_len = 0;
        if (bsec_state_load(state, &state_len) && state_len > 0) {
            if (bsec_port_set_state(state, state_len) == 0) {
                ESP_LOGI(TAG, "Restored BSEC state (%u bytes).", state_len);
            } else {
                ESP_LOGW(TAG, "Failed to apply saved BSEC state.");
            }
        } else {
            ESP_LOGI(TAG, "No previous BSEC state in NVS (fresh start).");
        }
    }

    /* Subscribe to desired virtual sensors (LP ≈ 3s cadence) */
    const bsec_virtual_sensor_t subs[] = {
        BSEC_OUTPUT_IAQ,
        BSEC_OUTPUT_CO2_EQUIVALENT,
        BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
        BSEC_OUTPUT_RAW_PRESSURE,   // <-- pressure in Pa
    };
    if (bsec_port_update_subscription(subs, sizeof(subs)/sizeof(subs[0]), BSEC_SAMPLE_RATE_LP) != 0) {
        ESP_LOGE(TAG, "Subscription failed");
        vTaskDelete(NULL);
        return;
    }

    /* Loop variables */
    bsec_output_t outputs[BSEC_NUMBER_OUTPUTS] = {0};
    uint8_t n_outputs_cap = BSEC_NUMBER_OUTPUTS;
    uint64_t next_call_ms = 0;

    /* State save policy */
    int64_t last_state_save_ms = (int64_t)(esp_timer_get_time() / 1000); // ms
    const int64_t save_period_ms = 15 * 60 * 1000; // 15 minutes
    bool saved_once_at_acc3 = false;

    /* Main loop */
    const TickType_t fallback_delay = pdMS_TO_TICKS(3000);
    while (1) {
        uint8_t n_outputs = n_outputs_cap;
        int rc = bsec_port_run_and_fetch(outputs, &n_outputs, &next_call_ms);
        if (rc != 0 || n_outputs == 0) {
            ESP_LOGW(TAG, "No outputs this cycle; retrying.");
            vTaskDelay(fallback_delay);
            continue;
        }

        float iaq = NAN, co2 = NAN, bvoc = NAN, t = NAN, rh = NAN, p_pa = NAN;
        int8_t iaq_acc = 0, co2_acc = 0, bvoc_acc = 0;

        for (uint8_t i = 0; i < n_outputs; ++i) {
            const bsec_output_t *o = &outputs[i];
            switch (o->sensor_id) {
                case BSEC_OUTPUT_IAQ:
                    iaq = o->signal; iaq_acc = o->accuracy; break;
                case BSEC_OUTPUT_CO2_EQUIVALENT:
                    co2 = o->signal; co2_acc = o->accuracy; break;
                case BSEC_OUTPUT_BREATH_VOC_EQUIVALENT:
                    bvoc = o->signal; bvoc_acc = o->accuracy; break;
                case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE:
                    t = o->signal; break;
                case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY:
                    rh = o->signal; break;
                case BSEC_OUTPUT_RAW_PRESSURE:
                    p_pa = o->signal; break;       // units: Pa
                default: break;
            }
        }

        /* Log with accuracy strings; pressure in hPa */
        ESP_LOGI(TAG,
                 "IAQ=%s  CO2eq=%s  bVOCeq=%s  T=%s  RH=%s  P=%s",
                 isnan(iaq)  ? "--" : ({ static char buf[32]; snprintf(buf, sizeof(buf), "%.1f (%s)", iaq, acc_text(iaq_acc)); buf; }),
                 isnan(co2)  ? "--" : ({ static char buf[32]; snprintf(buf, sizeof(buf), "%.1f ppm (%s)", co2, acc_text(co2_acc)); buf; }),
                 isnan(bvoc) ? "--" : ({ static char buf[32]; snprintf(buf, sizeof(buf), "%.3f ppm (%s)", bvoc, acc_text(bvoc_acc)); buf; }),
                 isnan(t)    ? "--" : ({ static char buf[32]; snprintf(buf, sizeof(buf), "%.2f°C", t); buf; }),
                 isnan(rh)   ? "--" : ({ static char buf[32]; snprintf(buf, sizeof(buf), "%.2f%%", rh); buf; }),
                 isnan(p_pa) ? "--" : ({ static char buf[32]; snprintf(buf, sizeof(buf), "%.2f hPa", p_pa / 100.0f); buf; })
                );

        /* Save BSEC state periodically or once when IAQ accuracy reaches 3 */
        int64_t now_ms = (int64_t)(esp_timer_get_time() / 1000);
        bool time_to_save = (now_ms - last_state_save_ms) >= save_period_ms;
        bool acc3_event   = (iaq_acc >= 3) && !saved_once_at_acc3;

        if (time_to_save || acc3_event) {
            uint8_t blob[BSEC_MAX_STATE_BLOB_SIZE] = {0};
            uint32_t blob_len = sizeof(blob);
            if (bsec_port_get_state(blob, &blob_len) == 0 && blob_len > 0) {
                bsec_state_save(blob, blob_len);
                ESP_LOGI(TAG, "Saved BSEC state (%u bytes)%s",
                         blob_len, acc3_event ? " [IAQ accuracy=3]" : "");
                last_state_save_ms = now_ms;
                if (acc3_event) saved_once_at_acc3 = true;
            }
        }

        /* Use BSEC's schedule if provided */
        if (next_call_ms != 0) {
            int64_t ms_to_wait = (int64_t)next_call_ms - (int64_t)(esp_timer_get_time() / 1000);
            if (ms_to_wait < 0) ms_to_wait = 0;
            vTaskDelay(pdMS_TO_TICKS((uint32_t)ms_to_wait));
        } else {
            vTaskDelay(fallback_delay);
        }
    }
}
