# Composant principal du projet AEYO (détecteur de gaz)
# En ESP-IDF v6.x, les pilotes sont des composants séparés : il faut les déclarer.
# Le client MQTT (espressif/mqtt) est déclaré dans idf_component.yml : le Component
# Manager l'ajoute automatiquement aux dépendances, il ne faut pas l'écrire ici.
idf_component_register(
    SRCS "aeyo.c" "wifi_mqtt.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_adc           # ADC oneshot + calibration
        esp_driver_gpio   # driver/gpio.h (LEDs)
        esp_driver_ledc   # driver/ledc.h (buzzer PWM)
        nvs_flash         # nvs_flash.h + nvs.h (seuil sauvegardé)
        esp_wifi          # esp_wifi.h (Wi-Fi station)
        esp_netif         # esp_netif.h (pile TCP/IP)
        esp_event         # esp_event.h (événements Wi-Fi / IP / MQTT)
        esp_pm            # esp_pm.h (DFS + Light Sleep automatique)
        esp_timer         # esp_timer.h (horodatage pour le mode ÉCO et le rapport)
)
