# Composant principal du projet AEYO (détecteur de gaz)
# En ESP-IDF v6.x, les pilotes sont des composants séparés : il faut les déclarer.
idf_component_register(
    SRCS "aeyo.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_adc           # ADC oneshot + calibration
        esp_driver_gpio   # driver/gpio.h (LEDs)
        esp_driver_ledc   # driver/ledc.h (buzzer PWM)
        nvs_flash         # nvs_flash.h + nvs.h (seuil sauvegardé)
)
