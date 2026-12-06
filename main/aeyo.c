#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#define LED_VERTE  GPIO_NUM_5
#define LED_ROUGE  GPIO_NUM_7
#define BUZZER     GPIO_NUM_10

void app_main(void)
{
    /* LED en sortie */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << LED_VERTE) | (1ULL << LED_ROUGE),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);

    /* Buzzer en PWM 2 kHz, rapport cyclique à 0 au départ */
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT, .freq_hz = 2000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&t);
    ledc_channel_config_t c = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0, .gpio_num = BUZZER, .duty = 0,
    };
    ledc_channel_config(&c);

    while (1) {
        gpio_set_level(LED_VERTE, 1); gpio_set_level(LED_ROUGE, 0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        gpio_set_level(LED_VERTE, 0); gpio_set_level(LED_ROUGE, 1);
        vTaskDelay(pdMS_TO_TICKS(1000));
        gpio_set_level(LED_ROUGE, 0);
        for (int i = 0; i < 3; i++) {          /* 3 bips */
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 512);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
            vTaskDelay(pdMS_TO_TICKS(200));
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}