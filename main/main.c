// main.c (sensor-only)
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "sensor_iaq.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "sensor-only build");

    // NVS for BSEC state persistence
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    // start the BSEC task (prints IAQ/CO2eq/bVOCeq/T/RH + accuracy)
    sensor_iaq_start();

    // app_main can return; tasks keep running
}
