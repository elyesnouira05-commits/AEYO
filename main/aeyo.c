#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

static const char *TAG = "MQ5";

void app_main(void)
{
    /* ADC1 canal 0 = GPIO1 */
    adc_oneshot_unit_handle_t adc;
    adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&ucfg, &adc));

    adc_oneshot_chan_cfg_t ccfg = {
        .atten = ADC_ATTEN_DB_12,       /* plage 0 à ~3,1 V */
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, ADC_CHANNEL_0, &ccfg));

    /* Calibration pour obtenir des millivolts fiables */
    adc_cali_handle_t cali;
    adc_cali_curve_fitting_config_t cal = {
        .unit_id = ADC_UNIT_1, .chan = ADC_CHANNEL_0,
        .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cal, &cali));

    while (1) {
        int brut, mv;
        adc_oneshot_read(adc, ADC_CHANNEL_0, &brut);
        adc_cali_raw_to_voltage(cali, brut, &mv);
        ESP_LOGI(TAG, "brut=%d  tension=%d mV", brut, mv);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}